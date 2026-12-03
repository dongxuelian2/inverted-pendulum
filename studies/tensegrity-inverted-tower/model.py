"""A two-storey compression-isolated tensegrity with overlapping load paths."""

from dataclasses import dataclass
import numpy as np
from scipy.optimize import linprog
from scipy.linalg import null_space

G = np.array([0., 0., -9.81])


def ring(radius, height, phase):
    phi = phase+2*np.pi*np.arange(3)/3
    return np.column_stack([radius*np.cos(phi), radius*np.sin(phi), np.full(3,height)])


def topology(interlaced=True, angle=np.deg2rad(158.)):
    angle = float(angle)
    positions, rods, cables = [], [], []
    for i in range(2):
        base, top = 6*i, 6*i+3
        positions.extend(ring(.27, .39*i, angle*i))
        positions.extend(ring(.27, .39*i+.55, angle*(i+1)))
        for j in range(3):
            k = (j+1) % 3
            rods.append([base+j, top+j])
            cables += [[base+j,base+k],[top+j,top+k],[base+j,top+(j-1)%3]]
            if i:
                cables.append([3+j,base+j])
                if interlaced:
                    cables += [[3+j,base+k],[3+k,base+j]]
    return np.asarray(positions), np.asarray(rods), np.asarray(cables)


@dataclass(frozen=True)
class Hardware:
    stiffness: float = 280.
    damping: float = 1.6
    rod_mass: float = .125
    foot_mass: float = .44
    upper_endpoint_payload: float = .055
    ground_friction: float = .82
    modulus_pa: float = 68e9
    tube_outer_radius: float = .004
    tube_inner_radius: float = .0032


class Tower:
    def __init__(self, hw=Hardware(), interlaced=True, prestress=4., angle=np.deg2rad(158.)):
        self.hw = hw
        self.q0, self.rods, self.cables = topology(interlaced,angle)
        self.mobile = self.q0[3:].size
        self.mass = np.full(len(self.q0), hw.rod_mass/2)
        self.mass[-3:] += hw.upper_endpoint_payload
        self.mass[:3] += hw.foot_mass
        self.inverse = np.repeat(1/self.mass[3:], 3)
        self.gravity = np.tile(G, len(self.q0)-3)
        self.lengths = self.member_geometry(self.q0, self.rods)[0]
        self.tension0, self.compression0, self.support0 = self.trim(prestress)
        active_l = self.member_geometry(self.q0, self.cables)[0]
        self.rest = active_l-self.tension0/hw.stiffness
        self.start = np.r_[self.q0[3:].ravel(), np.zeros(self.mobile), self.rest]

    def member_geometry(self, q, edges):
        source, target = edges.T
        difference = q[target]-q[source]
        length = np.linalg.norm(difference, axis=1)
        direction = difference/length[:, None]
        rows = np.zeros((len(edges), len(q), 3))
        inds = np.arange(len(edges))
        rows[inds, source] = -direction
        rows[inds, target] = direction
        return length, rows.reshape(len(edges), -1)

    def trim(self, prestress):
        _, jc = self.member_geometry(self.q0, self.cables)
        _, js = self.member_geometry(self.q0, self.rods)
        n = len(self.cables)
        gravity = (self.mass[:,None]*G).ravel()
        eq = np.column_stack([-jc.T, js.T, np.eye(len(gravity))[:,:9]])
        a = np.zeros((12, n+len(js)+9))
        for i in range(3):
            for j in range(4):
                a[4*i+j,n+len(js)+3*i+j//2] = 1 if j%2==0 else -1
                a[4*i+j,n+len(js)+3*i+2] = -self.hw.ground_friction/np.sqrt(2)
        min_t = np.full(n, prestress*.045)
        min_t[np.arange(n)<9] = prestress*.18
        bounds = [*( (float(t), 25.) for t in min_t ),
                  *((0.,90.) for _ in js), *((None,None), (None,None), (0.,None))*3]
        w = np.r_[np.ones(n),np.full(len(js),.05), np.zeros(9)]
        sol = linprog(w,A_eq=eq,b_eq=-gravity,A_ub=a,b_ub=np.zeros(len(a)),
                      bounds=bounds,method="highs")
        if not sol.success:
            raise ValueError(sol.message)
        return sol.x[:n], sol.x[n:n+len(js)], sol.x[-9:].reshape(3,3)

    def coordinates(self, state):
        return np.vstack([self.q0[:3], state[:self.mobile].reshape(-1,3)])

    def Jacobians(self, q):
        length, jc = self.member_geometry(q,self.cables)
        delta = q[self.rods[:,1]]-q[self.rods[:,0]]
        js = self.member_geometry(q,self.rods)[1]*np.linalg.norm(delta,axis=1)[:,None]
        return length,jc,delta,js

    def tension(self, extension, speed, failed):
        force = np.where(extension>0., np.maximum(0.,self.hw.stiffness*extension
                                                   +self.hw.damping*speed),0.)
        if failed:
            force[list(failed)] = 0.
        return force

    def properties(self, state, failed=(), rest_rate=0.):
        q = self.coordinates(state)
        v = state[self.mobile:2*self.mobile]
        velocities = np.r_[np.zeros(9),v].reshape(-1,3)
        relative = velocities[self.rods[:,1]]-velocities[self.rods[:,0]]
        length, all_cable, delta, all_rod = self.Jacobians(q)
        jc, js = all_cable[:,9:], all_rod[:,9:]
        speed = jc@v
        force = self.tension(length-state[2*self.mobile:], speed-rest_rate, failed)
        free = self.gravity-self.inverse*(jc.T@force)
        error = (np.sum(delta**2,axis=1)-self.lengths**2)/2
        normal_goal = -np.sum(relative*relative, axis=1)-36*error-12*(js@v)
        gram = (js*self.inverse)@js.T
        multiplier = np.linalg.solve(gram, normal_goal-js@free)
        acceleration = free+(js*self.inverse).T@multiplier
        total = (-all_cable.T@force+all_rod.T@multiplier).reshape(-1,3)
        support = -total[:3]-self.mass[:3,None]*G
        compression = multiplier*np.linalg.norm(delta,axis=1)
        return acceleration, force, compression, support, error

    def compliant_properties(self, state, failed=(), rest_rate=0.):
        """Finite axial-compliance verification for a tube of modulus E."""
        q = self.coordinates(state)
        velocity = state[self.mobile:2*self.mobile]
        cable_lengths, all_cable = self.member_geometry(q, self.cables)
        lengths, all_rod = self.member_geometry(q, self.rods)
        jc, js = all_cable[:,9:], all_rod[:,9:]
        stiffness = self.axial_stiffness
        unloaded = self.lengths+self.compression0/stiffness
        compression = stiffness*(unloaded-lengths)-7.4*(js@velocity)
        tension = self.tension(cable_lengths-state[2*self.mobile:],
                               jc@velocity-rest_rate, failed)
        force = -all_cable.T@tension+all_rod.T@compression
        support = -force[:9].reshape(3,3)-self.mass[:3,None]*G
        return (self.gravity+self.inverse*force[9:], tension, compression, support,
                (lengths**2-self.lengths**2)/2)

    def energy(self, state, failed=(), compliant=False):
        q = self.coordinates(state)
        speed = state[self.mobile:2*self.mobile]
        lengths = self.member_geometry(q, self.cables)[0]
        extension = np.maximum(lengths-state[2*self.mobile:], 0.)
        if failed:
            extension[list(failed)] = 0.
        elastic = .5*self.hw.stiffness*np.sum(extension**2)
        if compliant:
            rod = self.member_geometry(q, self.rods)[0]
            change = self.lengths+self.compression0/self.axial_stiffness-rod
            elastic += .5*self.axial_stiffness@(change**2)
        return .5*np.sum(speed**2/self.inverse)-self.mass@(q@G)+elastic

    @property
    def axial_stiffness(self):
        h = self.hw
        area = np.pi*(h.tube_outer_radius**2-h.tube_inner_radius**2)
        return h.modulus_pa*area/self.lengths

    def stiffness(self):
        q = self.q0
        _, jc, _, js = self.Jacobians(q)
        kinetic_basis = null_space(js[:,9:]*np.sqrt(self.inverse))
        matrix = np.zeros((3*len(q), 3*len(q)))
        density = np.r_[self.tension0,-self.compression0]
        for (i,j), value, k in zip(np.vstack([self.cables,self.rods]), density,
                                   np.r_[np.full(len(self.cables),self.hw.stiffness),
                                         np.zeros(len(self.rods))]):
            edge=q[j]-q[i]
            dist=np.linalg.norm(edge)
            direction=edge/dist
            rr=np.outer(direction,direction)
            block=k*rr+(value/dist)*(np.eye(3)-rr)
            for a,b,scale in [(i,i,1),(j,j,1),(i,j,-1),(j,i,-1)]:
                matrix[3*a:3*a+3,3*b:3*b+3]+=scale*block
        lift=np.sqrt(self.inverse)[:,None]*kinetic_basis
        tangent=lift.T@matrix[9:,9:]@lift
        structure=np.column_stack([jc[:,9:].T,js[:,9:].T])
        actuator = lift.T@jc[:,9:].T
        coefficients = np.linalg.svd(actuator, compute_uv=False)
        return {"winch_acceleration_rank": int(np.linalg.matrix_rank(actuator)),
                "tangent_dimension": int(tangent.shape[0]),
                "smallest_nonzero_winch_singular_value": float(
                    min(coefficients[coefficients > 1e-10])),
                "tangent_modes": np.linalg.eigvalsh(tangent).tolist(),
                "static_self_stress_dimension": null_space(structure).shape[1],
                "unsupported_first_order_mechanisms": null_space(structure.T).shape[1]}

    @property
    def buckling(self):
        h=self.hw
        moment=np.pi*(h.tube_outer_radius**4-h.tube_inner_radius**4)/4
        return np.pi**2*h.modulus_pa*moment/self.lengths**2


def rod_clearance(q, rods):
    def point_segment(p, a, d):
        t = np.clip((p-a)@d/(d@d), 0., 1.)
        return np.linalg.norm(p-a-t*d)
    minimum = np.inf
    for i, (a, b) in enumerate(q[rods]):
        u = b-a
        for c, d in q[rods[i+1:]]:
            v = d-c
            gram = np.array([[u@u, -u@v],[-v@u,v@v]])
            rhs = np.array([u@(c-a),-v@(c-a)])
            if np.linalg.det(gram) > 1e-13:
                s, t = np.linalg.solve(gram,rhs)
                if 0. <= s <= 1. and 0. <= t <= 1.:
                    minimum = min(minimum,float(np.linalg.norm(a+s*u-c-t*v)))
            minimum = min(minimum, point_segment(a,c,v),point_segment(b,c,v),
                          point_segment(c,a,u),point_segment(d,a,u))
    return float(minimum)
