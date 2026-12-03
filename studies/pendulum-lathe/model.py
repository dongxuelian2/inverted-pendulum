"""Reduced-coordinate multibody dynamics, compliant constraints, and contact forces."""

import numpy as np
from numba import njit

from geometry import (
    ANCHORS, ARM, ARM_MASS, AXES, CHANGER, COUNT, FRONT, GRAVITY, HEAD, JOINT_DRAG,
    LENGTH, LOADER, LOWER, MOTOR_INERTIA, NQ, PAIRS, REAR, REST, RIGID_BASE, ROTOR_POLAR, TAIL, UPPER, WORK,
    arm_frames, arm_kinematics, cross, point, shapes, slider, stock_point, work_basis,
)
from machining import cutting_force, surface

# Static geometry stays in the plant. Latch fractions and cutter enables are hybrid states.
BRACE_MASS = .22
BRACE_K = 118.
BRACE_D = 10.
CLAMP_K = 36_000.
CLAMP_LIMIT = 600.
GAP = 14e-6
COLLET_TORQUE = 10.
COLLET_SLIP = 4.5
TAIL_SLIP = 2.8
CAPTURE_X = .195


@njit(cache=True)
def add_body(mass, h, energy, m, r, j, acc, frame, angular, angular_bias, inertia, v):
    world_inertia = (frame*inertia) @ frame.T
    omega = angular @ v
    mass += m*(j.T @ j) + angular.T @ world_inertia @ angular
    gravity = np.array([0., 0., GRAVITY])
    h += j.T @ (m*(acc + gravity))
    h += angular.T @ (world_inertia @ angular_bias + cross(omega, world_inertia @ omega))
    return energy + m*GRAVITY*r[2]


@njit(cache=True)
def arm_dynamics(q, v, station, anchors):
    r1, g1, b1, r2, g2, b2, r3, g3, b3 = arm_frames(q, v)
    mass = np.diag(MOTOR_INERTIA.copy())
    h = np.zeros(ARM)
    potential = 0.
    elbow_offset = LOWER*r1[:, 2]
    elbow = anchors[station] + elbow_offset
    j, a = point(.5*elbow_offset, g1, b1, v)
    m = ARM_MASS[station]
    potential = add_body(mass,h,potential,m[0],anchors[station]+.5*elbow_offset,j,a,
                         r1,g1,b1,m[0]*np.array([LOWER**2/12, LOWER**2/12, .0018]),v)
    je, be = point(elbow_offset, g1, b1, v)
    # Two upper bodies share sampled orientation and slide at different stroke ratios.
    for b in range(2):
        offset, jac, acc = slider(r2,g2,b2,q,v,.23+.21*b,.18+.65*b)
        potential = add_body(mass,h,potential,m[1+b],elbow+offset,je+jac,be+acc,
                             r2,g2,b2,m[1+b]*np.array([.021,.021,.0013]),v)
    offset, jac, acc = slider(r2,g2,b2,q,v,UPPER,1.)
    wrist, jw, bw = elbow+offset, je+jac, be+acc
    potential = add_body(mass,h,potential,m[3],wrist,jw,bw,r2,g2,b2,
                         m[3]*np.array([.011,.016,.012]),v)
    potential = add_body(mass,h,potential,m[4],wrist,jw,bw,r3,g3,b3,
                         np.array([ROTOR_POLAR[station],.008,.008]),v)
    # Nonlinear elastomer end stops on the slider. Zero preload inside free stroke.
    stop = q[4] - min(.31,max(-.42,q[4]))
    h[4] += 7800.*stop
    potential += 3900.*stop*stop
    return mass, h, potential


@njit(cache=True)
def stock_dynamics(pos, j, acc, gram, bend, q):
    jac = j.reshape((18,10))
    tensors = np.ascontiguousarray(j.transpose(0,2,1)).reshape((6,30))
    weighted = np.ascontiguousarray((gram @ tensors).reshape((6,10,3)).transpose(0,2,1))
    mass = jac.T @ weighted.reshape((18,10))
    g = acc.copy()
    g[0,2] += GRAVITY
    h = jac.T @ (gram @ g).reshape(18)
    h[6:] += bend @ q[6:]
    potential = GRAVITY*(gram[0] @ pos[:,2].copy()) + .5*(q[6:] @ bend @ q[6:])
    return mass, h, potential


@njit(cache=True)
def attach(delta, relative_velocity, strength, stiffness, damping, gap, limit):
    """Backlash followed by a saturating Kelvin-Voigt attachment."""
    displacement = np.sign(delta)*np.maximum(np.abs(delta)-gap,0.)
    z = stiffness*displacement/limit
    normal = -strength*(limit*np.tanh(z) + damping*relative_velocity)
    potential = strength*(limit**2/stiffness)*np.sum(np.logaddexp(z,-z)-np.log(2.))
    dissipation = strength*damping*(relative_velocity @ relative_velocity)
    return normal, potential, dissipation


@njit(cache=True)
def wrist_data(q, v, anchors):
    elbows, wrists, points = np.zeros((COUNT,3)), np.zeros((COUNT,3)), np.zeros((COUNT,3))
    elbow_j = np.zeros((COUNT,3,ARM))
    elbow_a = np.zeros((COUNT,3))
    point_j = np.zeros((COUNT,3,ARM))
    orient = np.zeros((COUNT,3,3))
    angl = np.zeros((COUNT,3,ARM))
    for m in range(COUNT):
        sl = slice(m*ARM,(m+1)*ARM)
        data = arm_kinematics(q[sl],v[sl],m,anchors)
        elbows[m],elbow_j[m],elbow_a[m],wrists[m],_,_,points[m],point_j[m] = data[:8]
        orient[m], angl[m] = data[8], data[12]
    return elbows, elbow_j, elbow_a, wrists, points, point_j, orient, angl


@njit(cache=True)
def brace_dynamics(mass, bias, qvel, elbows, jac, acc, anchors, stiffness_scale):
    potential, dissipation = 0., 0.
    loads = np.zeros(len(PAIRS))
    for k in range(len(PAIRS)):
        a, b = PAIRS[k]
        ia, ib = slice(a*ARM,(a+1)*ARM), slice(b*ARM,(b+1)*ARM)
        delta = elbows[b]-elbows[a]
        length = np.linalg.norm(delta)
        direction = delta/length
        va, vb = jac[a] @ qvel[ia], jac[b] @ qvel[ib]
        rate = direction @ (vb-va)
        strain = length-np.linalg.norm(anchors[a]-anchors[b])
        ja, jb = -(direction @ jac[a]), direction @ jac[b]
        # Reduced axial inertia of a telescoping tie plus its midpoint translation.
        curvature = (np.sum((vb-va)**2)-rate*rate)/length
        l_bias = direction @ (acc[b]-acc[a]) + curvature
        midpoint_grav = .5*(acc[a]+acc[b]) + np.array([0.,0.,GRAVITY])
        m = BRACE_MASS*stiffness_scale
        ma, mb = .5*jac[a], .5*jac[b]
        mass[ia,ia] += m*(ma.T @ ma + .25*np.outer(ja,ja))
        mass[ib,ib] += m*(mb.T @ mb + .25*np.outer(jb,jb))
        coupled = m*(ma.T @ mb + .25*np.outer(ja,jb))
        mass[ia,ib] += coupled
        mass[ib,ia] += coupled.T
        force = stiffness_scale*(BRACE_K*strain + BRACE_D*rate)
        bias[ia] += m*(ma.T @ midpoint_grav + .25*ja*l_bias) + ja*force
        bias[ib] += m*(mb.T @ midpoint_grav + .25*jb*l_bias) + jb*force
        potential += m*GRAVITY*.5*(elbows[a,2]+elbows[b,2]) + .5*BRACE_K*stiffness_scale*strain**2
        dissipation += BRACE_D*stiffness_scale*rate*rate
        loads[k] = force
    return potential,dissipation,loads


@njit(cache=True)
def relative_observation(wpos, wjac, b, g, gr, p, j, v_arm, v_work, spin):
    """Return axial position, material azimuth, edge radius, and the relative point velocity."""
    x = (p-wpos[0]) @ b[:,0]
    center, _ = stock_point(wpos,wjac,x)
    radial = p-center
    y, z = radial @ b[:,1], radial @ b[:,2]
    angle = np.arctan2(z,y)
    r = max(1e-9,np.hypot(y,z))
    material_angle = angle-spin
    fixed, jw = stock_point(wpos,wjac,x,r*np.cos(material_angle),r*np.sin(material_angle))
    velocity = j @ v_arm-jw @ v_work
    normal = (y*b[:,1]+z*b[:,2])/r
    tangent = cross(b[:,0],normal)
    return x,material_angle,r,velocity,normal,tangent,jw


@njit(cache=True)
def contact_force(q, v, wpos, wjac, b, g, gr, arms, latches, cutter, finish, grid, dx, da, gain):
    points, jac, orient, angular = arms
    load = np.zeros(NQ)
    interfaces = np.zeros((COUNT,3))
    cut_state = np.zeros((2,4))
    potential, dissipate, cutting_power, contact_power = 0.,0.,0.,0.
    max_gap, unwanted = 0.,0.
    vw = v[WORK:]
    for m in (HEAD,TAIL,LOADER):
        frac = latches[m]
        if frac <= 0.:
            continue
        sl = slice(m*ARM,(m+1)*ARM)
        va = v[sl]
        for side in (-1,1):
            if (m == HEAD and side == 1) or (m == TAIL and side == -1):
                continue
            x = side*(CAPTURE_X if m == LOADER else LENGTH/2)
            p, jp = points[m],jac[m]
            if m == LOADER:
                offset = x*orient[m,:,0]
                oj, _ = point(offset,angular[m],np.zeros(3),va)
                p, jp = p+offset,jp+oj
            center, jc = stock_point(wpos,wjac,x)
            error = center-p
            relative_v = jc @ vw-jp @ va
            # Tail cone floats axially; independent radial centering remains.
            compliance = np.array([.32,1.,1.]) if m == TAIL else np.ones(3)
            stiffness = 17_000. if m == LOADER else CLAMP_K
            damping = 56. if m == LOADER else 105.
            force, e, d = attach(error*compliance,relative_v*compliance,frac,
                                 stiffness,damping,GAP,CLAMP_LIMIT)
            force *= compliance
            load[WORK:] += jc.T @ force
            load[sl] -= jp.T @ force
            interfaces[m] -= force
            potential += e
            dissipate += d
            if m != LOADER:
                max_gap = max(max_gap,np.linalg.norm(error))
        if m in (HEAD,TAIL,LOADER):
            axis = b[:,0].copy()
            jr = axis @ angular[m]
            if m == LOADER:
                jr[5] = 0.
            js = axis @ gr
            slip = jr @ va-js @ vw
            torque = frac*(COLLET_TORQUE if m == HEAD else 1.4)*np.tanh(
                slip/(COLLET_SLIP if m == HEAD else TAIL_SLIP))
            load[sl] -= jr*torque
            load[WORK:] += js*torque
            dissipate += torque*slip
    # A rolling steady rest is unilateral and carries no prescribed stock position.
    m = REST
    sl = slice(m*ARM,(m+1)*ARM)
    if latches[m] > 0.:
        p = points[m]
        x = (p-wpos[0]) @ b[:,0]
        center, jc = stock_point(wpos,wjac,x)
        down = p-center
        distance = np.linalg.norm(down)
        normal = down/max(distance,1e-9)
        angle = np.arctan2(normal @ b[:,2], normal @ b[:,1])-q[WORK+5]
        penetration = surface(grid,x,angle,dx,da)+.028-distance
        speed = normal @ (jac[m] @ v[sl]-jc @ vw)
        if penetration > 0. and abs(x) < LENGTH/2:
            force = latches[m]*normal*max(0.,min(340.,9900.*penetration)-48.*speed)
            load[sl] += jac[m].T @ force
            load[WORK:] -= jc.T @ force
            interfaces[m] += force
            potential += latches[m]*.5*9900.*penetration*penetration
            dissipate += max(0.,-((jac[m] @ v[sl]-jc @ vw) @ force)+latches[m]*9900.*penetration*speed)
    if latches[CHANGER] > 0.:
        a,c = slice(REAR*ARM,(REAR+1)*ARM),slice(CHANGER*ARM,(CHANGER+1)*ARM)
        error = points[REAR]-points[CHANGER]
        relative_v = jac[REAR] @ v[a] - jac[CHANGER] @ v[c]
        f,e,d = attach(error,relative_v,latches[CHANGER],6200.,42.,.001,160.)
        load[a] += jac[REAR].T @ f
        load[c] -= jac[CHANGER].T @ f
        interfaces[REAR] += f
        interfaces[CHANGER] -= f
        potential += e
        dissipate += d
    for i,m in enumerate((FRONT,REAR)):
        sl = slice(m*ARM,(m+1)*ARM)
        x, phase, radius, speed, outward, tangent, jw = relative_observation(
            wpos,wjac,b,g,gr,points[m],jac[m],v[sl],vw,q[WORK+5])
        stock_spin = (gr @ vw) @ b[:,0]
        axial_speed = speed @ b[:,0]
        radial_speed = speed @ outward
        enabled = cutter[i] and abs(stock_spin) > 15. and abs(x) < .286
        cut_state[i] = np.array([x,phase,radius,1. if enabled else 0.])
        if abs(x) >= LENGTH*.5:
            continue
        ahead = phase - np.sign(stock_spin)*.51*da
        depth = surface(grid,x,ahead if enabled else phase,dx,da)-radius
        if depth <= 0.:
            continue
        if enabled:
            fr,fa,ft = cutting_force(depth,axial_speed,stock_spin,radial_speed,gain,finish[i])
            f = fr*outward - fa*b[:,0] + np.sign(stock_spin)*ft*tangent
            cutting_power += -(f @ speed)
        else:
            fr = min(1800.,20_000.*depth+110.*max(0.,-radial_speed))
            f = fr*outward
            contact_power += -(f @ speed)
            unwanted = max(unwanted,depth)
            potential += 10_000.*depth*depth
        load[sl] += jac[m].T @ f
        load[WORK:] -= jw.T @ f
        interfaces[m] += f
    return load,potential,dissipate,cutting_power,contact_power,interfaces,cut_state,max_gap,unwanted


@njit(cache=True)
def assemble(q,v,anchors,gram,bending,brace):
    mass = np.zeros((NQ,NQ))
    h = np.zeros(NQ)
    potential = 0.
    for m in range(COUNT):
        sl = slice(m*ARM,(m+1)*ARM)
        mass[sl,sl],h[sl],u = arm_dynamics(q[sl],v[sl],m,anchors)
        potential += u
    arms = wrist_data(q,v,anchors)
    bs = brace_dynamics(mass,h,v,arms[0],arms[1],arms[2],anchors,brace)
    work = work_basis(q[WORK:],v[WORK:])
    mass[WORK:,WORK:],h[WORK:],u = stock_dynamics(work[0],work[1],work[2],gram,bending,q[WORK:])
    drag = np.empty(NQ)
    for m in range(COUNT):
        drag[m*ARM:(m+1)*ARM] = JOINT_DRAG
    drag[WORK:WORK+6] = np.array([.16,.16,.18,.012,.012,.0017])
    drag[WORK+6:] = .0014*np.diag(bending)+2.
    return mass,h,potential+u+bs[0],drag,arms,work,bs[1],bs[2]


@njit(cache=True)
def plant(q,v,anchors,gram,bending,brace,latches,cutter,finish,grid,dx,da,gain):
    mass,h,energy,drag,arms,w,brace_loss,brace_load = assemble(q,v,anchors,gram,bending,brace)
    contact = contact_force(q,v,w[0],w[1],w[3],w[4],w[6],(arms[4],arms[5],arms[6],arms[7]),
                           latches,cutter,finish,grid,dx,da,gain)
    kinetic = .5*(v @ mass @ v)
    return (mass,h+drag*v,kinetic+energy+contact[1],arms,w,contact[0],contact[5],contact[6],
            brace_loss+contact[2]+np.sum(drag*v*v),contact[3],contact[4],contact[7],contact[8],brace_load)


@njit(cache=True)
def acceleration(mass,rhs,rigid):
    if not rigid:
        return np.linalg.solve(mass,rhs)
    # Rigid comparison: conventional fixed bed idealizes the lower pivots; free joints retain dynamics.
    constrained = mass.copy()
    modified = rhs.copy()
    for m in RIGID_BASE:
        for d in range(2):
            k = m*ARM+d
            constrained[:,k] = 0.
            constrained[k,:] = 0.
            constrained[k,k] = 1.
            modified[k] = 0.
    return np.linalg.solve(constrained,modified)


def impulse(mass, velocity, jacobian, restitution=0.):
    """Frictionless active-set impulse on an already selected manifold."""
    response = np.linalg.solve(mass,jacobian.T)
    multipliers = np.linalg.solve(jacobian @ response,-(1.+restitution)*(jacobian @ velocity))
    return velocity+response @ multipliers,multipliers
