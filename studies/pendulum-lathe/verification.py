"""Independent energy differentiation and full-coordinate closed-chain checks."""

import numpy as np

from geometry import (ARM, ARM_MASS, COUNT, GRAVITY, LOWER, MOTOR_INERTIA, NQ,
                      PAIRS, ROTOR_POLAR, UPPER, WORK)
from model import BRACE_K, BRACE_MASS, assemble


def rotation(axis, angle):
    """Complex-safe Rodrigues formula independent of the production joint recursion."""
    unit = np.eye(3)[axis]
    wedge = np.array([[0.,-unit[2],unit[1]],[unit[2],0.,-unit[0]],[-unit[1],unit[0],0.]])
    return np.eye(3)+np.sin(angle)*wedge+(1.-np.cos(angle))*(wedge @ wedge)


def position_map(q, anchors):
    bodies, frames, elbows = [], [], []
    for station in range(COUNT):
        a,b,c,d,stroke,rotor = q[station*ARM:(station+1)*ARM]
        r = rotation(1,b) @ rotation(0,a)
        s = r @ rotation(1,d) @ rotation(0,c)
        t = s @ rotation(0,rotor)
        elbow = anchors[station]+LOWER*r[:,2]
        end = elbow+(UPPER+stroke)*s[:,2]
        bodies.extend([.5*(anchors[station]+elbow),elbow+(.23+.18*stroke)*s[:,2],
                       elbow+(.44+.83*stroke)*s[:,2],end,end])
        frames.extend([r,s,s,s,t])
        elbows.append(elbow)
    w = q[WORK:]
    rock = rotation(2,w[3]) @ rotation(1,w[4])
    spin = rock @ rotation(0,w[5])
    stock = np.array([w[:3],rock[:,0],rock[:,1]*w[6]+rock[:,2]*w[7],
                      rock[:,1]*w[8]+rock[:,2]*w[9],spin[:,1],spin[:,2]])
    return np.array(bodies),np.array(frames),np.array(elbows),stock


def independent_energy(q, anchors, gram, bending, brace):
    pos,frames,elbows,stock = position_map(q,anchors)
    derivatives = [[],[],[],[]]
    for i in range(NQ):
        perturbed = q.astype(complex)
        perturbed[i] += 1e-29j
        for row,value in zip(derivatives,position_map(perturbed,anchors)):
            row.append(value.imag/1e-29)
    j,g,e,s = (np.moveaxis(np.array(d),0,-1) for d in derivatives)
    mass = np.zeros((NQ,NQ))
    u = 0.
    for i in range(COUNT):
        value = ARM_MASS[i]
        sl = slice(i*ARM,(i+1)*ARM)
        mass[sl,sl] += np.diag(MOTOR_INERTIA)
        inertia = np.array([value[0]*np.array([LOWER**2/12,LOWER**2/12,.0018]),
                            value[1]*np.array([.021,.021,.0013]),
                            value[2]*np.array([.021,.021,.0013]),
                            value[3]*np.array([.011,.016,.012]),[ROTOR_POLAR[i],.008,.008]])
        for k in range(5):
            index = i*5+k
            dv = j[index,:,sl]
            r = frames[index]
            angular = np.einsum("abj,cb->acj",g[index,:,:,sl],r)
            body_omega = r.T @ np.array([angular[2,1],angular[0,2],angular[1,0]])
            mass[sl,sl] += value[k]*dv.T @ dv+(body_omega.T*inertia[k]) @ body_omega
            u += value[k]*GRAVITY*pos[index,2]
        stroke = q[i*ARM+4]
        u += 3900.*(stroke-np.clip(stroke,-.42,.31))**2
    length_j = []
    for a,b in PAIRS:
        d = elbows[b]-elbows[a]
        length = np.linalg.norm(d)
        segment_j = d/length @ (e[b]-e[a])
        center_j = .5*(e[a]+e[b])
        strain = length-np.linalg.norm(anchors[b]-anchors[a])
        mass += BRACE_MASS*brace*(center_j.T @ center_j+.25*np.outer(segment_j,segment_j))
        u += BRACE_MASS*brace*GRAVITY*.5*(elbows[a,2]+elbows[b,2])+.5*BRACE_K*brace*strain**2
        length_j.append(segment_j)
    mass += np.einsum("abi,ac,cbj->ij",s,gram,s,optimize=True)
    u += GRAVITY*gram[0] @ stock[:,2]+.5*q[WORK+6:] @ bending @ q[WORK+6:]
    return mass,u,np.array(length_j)


def dynamic_audit(q,v,anchors,gram,bend,brace):
    eps = 2e-6
    mass,u,j = independent_energy(q,anchors,gram,bend,brace)
    mv = lambda x: independent_energy(x,anchors,gram,bend,brace)[0]
    mdot = (mv(q+eps*v)-mv(q-eps*v))/(2*eps)
    h = mdot @ v
    for i in range(NQ):
        dq = np.zeros(NQ)
        dq[i] = eps
        plus,up,_ = independent_energy(q+dq,anchors,gram,bend,brace)
        minus,um,_ = independent_energy(q-dq,anchors,gram,bend,brace)
        h[i] += (up-um-.5*v @ (plus-minus) @ v)/(2*eps)
    main = assemble(q,v,anchors,gram,bend,brace)
    # The assembled multibody vector contains linear axial tie damping.
    from model import BRACE_D
    h += brace*BRACE_D*j.T @ (j @ v)
    return {"mass_abs":float(np.max(np.abs(mass-main[0]))),"bias_abs":float(np.max(np.abs(h-main[1]))),
            "potential_abs_j":float(abs(u-main[2])),
            "smallest_mass_eigenvalue":float(np.linalg.eigvalsh(mass)[0])}


def closure_audit(q, v, anchors, gram, bend, brace=1.):
    mass,_,j = independent_energy(q,anchors,gram,bend,brace)
    inertia = BRACE_MASS*brace*.25
    a = np.c_[-j,np.eye(len(j))]
    m = np.block([[mass-inertia*j.T @ j,np.zeros((NQ,len(j)))],
                  [np.zeros((len(j),NQ)),inertia*np.eye(len(j))]])
    virtual = np.vstack((np.eye(NQ),j))
    epsilon = 1e-5
    jp = independent_energy(q+epsilon*v,anchors,gram,bend,brace)[2]
    jm = independent_energy(q-epsilon*v,anchors,gram,bend,brace)[2]
    convective = (jp-jm) @ v/(2*epsilon)
    forcing = np.linspace(-1.,1.,NQ+len(j))
    kkt = np.block([[m,-a.T],[a,np.zeros((len(j),len(j)))]])
    result = np.linalg.solve(kkt,np.r_[forcing,convective])
    full,reaction = result[:-len(j)],result[-len(j):]
    shift = np.r_[np.zeros(NQ),convective]
    reduced = np.linalg.solve(mass,virtual.T @ (forcing-m @ shift))
    return {
        "nullspace_abs":float(np.max(np.abs(a @ virtual))),
        "acceleration_constraint_abs":float(np.max(np.abs(a @ full-convective))),
        "reduced_full_acceleration_abs":float(np.max(np.abs(virtual @ reduced+shift-full))),
        "multiplier_virtual_work_abs":float(np.max(np.abs(virtual.T @ (a.T @ reaction)))),
    }


def impulse_audit(mass,jacobian,velocity,e):
    from model import impulse
    post,lam = impulse(mass,velocity,jacobian,e)
    exchange = mass @ (post-velocity)-jacobian.T @ lam
    actual_loss = .5*(velocity @ mass @ velocity-post @ mass @ post)
    expected_loss = -.5*(1.-e)*(jacobian @ velocity) @ lam
    return {"momentum_residual":float(np.linalg.norm(exchange)),
            "restitution_residual":float(np.linalg.norm(jacobian @ (post+e*velocity))),
            "loss_residual_j":float(abs(actual_loss-expected_loss))}
