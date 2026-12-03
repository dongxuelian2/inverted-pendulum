"""Planar rod, rectangular cavity and two-way discrete-element reactions."""
import numpy as np

WIDTH, LOW, HIGH = .25, .20, .86
SHELL_MASS, SHELL_CENTER, SHELL_INERTIA = .55, .42, .130
G = np.array([0., -9.81])
BEARING = .055


def quarter(vector):
    return np.stack((vector[..., 1], -vector[..., 0]), axis=-1)


def rotation(angle):
    c, s = np.cos(angle), np.sin(angle)
    return np.array([[c, -s], [s, c]])


class Cavity:
    def __init__(self, count, friction, restitution, dispersion, fill="granular",
                 radius_scale=1.):
        self.count, self.friction, self.fill = count, friction, fill
        self.base_radius = .025*radius_scale
        self.radius = self.base_radius*(1 + dispersion*np.sin(.82*np.arange(count)))
        self.particle_mass = .018*(self.radius/.025)**2
        self.inertia = self.particle_mass*self.radius**2/2
        self.stiffness = 2400.
        self.restitution = restitution
        self.i, self.j = np.triu_indices(count, 1)
        self.sides = np.array([[1., 0.], [-1., 0.], [0., 1.], [0., -1.]])
        self.side_offsets = np.array([WIDTH/2, WIDTH/2, -LOW, HIGH])
        self.payload = np.sum(self.particle_mass)
        if fill == "fixed":
            self.jbody = SHELL_INERTIA+self.payload*.52**2
            self.first = SHELL_MASS*SHELL_CENTER+self.payload*.52
        else:
            self.jbody = SHELL_INERTIA
            self.first = SHELL_MASS*SHELL_CENTER

    def packed(self):
        # Hanging rest has the free material at the cavity cap.
        if not self.count or self.fill == "fixed":
            return np.array([np.pi, 0.])
        spacing = 2.24*self.base_radius
        columns = int((WIDTH-.012)/spacing)
        row, column = np.divmod(np.arange(self.count), columns)
        local = np.column_stack(((column-(columns-1)/2)*spacing,
                                 HIGH-1.28*self.base_radius-row*spacing))
        return np.r_[np.pi, 0., (local@rotation(np.pi)).ravel(),
                     np.zeros(3*self.count)]

    def contacts(self, overlap, speed, tangential, effective_mass):
        elastic = self.stiffness*np.maximum(0., overlap)
        log_e = np.log(self.restitution)
        damp = -2*log_e*np.sqrt(self.stiffness*effective_mass/(np.pi**2+log_e**2))
        fn = np.maximum(0., elastic-damp*speed)*(overlap > 0.)
        ft = np.clip(-.68*tangential, -self.friction*fn, self.friction*fn)
        dissipation = (elastic-fn)*speed-ft*tangential
        return fn, ft, dissipation

    def liquid(self, distance, normal_speed, tangent_speed):
        """Compact-kernel barotropic pressure and pairwise viscosity."""
        i, j = self.i, self.j
        m = self.particle_mass
        h, reference, modulus = .092, .024, 26.
        q = distance/h
        taper = np.maximum(0., 1.-q)
        kernel = taper**4*(1.+4.*q)
        derivative = -20.*q*taper**3/h
        density = m.copy()
        np.add.at(density, i, m[j]*kernel)
        np.add.at(density, j, m[i]*kernel)
        compressed = np.maximum(0., density/reference-1.)
        potential = .5*modulus*m@(compressed**2)
        pressure = -(modulus/reference)*(compressed[i]+compressed[j])*m[i]*m[j]*derivative
        dissipative_n = -.95*kernel*normal_speed
        dissipative_t = -.53*kernel*tangent_speed
        heat = -(dissipative_n*normal_speed+dissipative_t*tangent_speed)
        return pressure+dissipative_n, dissipative_t, heat, potential

    def assemble(self, s, motor, details=False):
        angle, rate = s[:2]
        arm = .0
        heat = elastic_energy = 0.
        contact_count = 0
        max_overlap = 0.
        edges = []
        if self.count and self.fill != "fixed":
            n, i, j = self.count, self.i, self.j
            p = s[2:2+2*n].reshape(n, 2)
            v = s[2+2*n:2+4*n].reshape(n, 2)
            spin = s[2+4*n:2+5*n]
            radius, mass = self.radius, self.particle_mass
            diff = p[i]-p[j]
            length = np.maximum(np.linalg.norm(diff, axis=1), 1e-10)
            normal = diff/length[:, None]
            tang = quarter(normal)
            overlap = radius[i]+radius[j]-length
            ri = -(radius[i]-overlap/2)[:, None]*normal
            rj = (radius[j]-overlap/2)[:, None]*normal
            relative = v[i]-v[j]+spin[i, None]*quarter(ri)-spin[j, None]*quarter(rj)
            speed_n = np.einsum("ij,ij->i", relative, normal)
            speed_t = np.einsum("ij,ij->i", relative, tang)
            if self.fill == "liquid":
                fn, ft, loss, interaction_energy = self.liquid(length, speed_n, speed_t)
            else:
                fn, ft, loss = self.contacts(overlap, speed_n, speed_t,
                                             mass[i]*mass[j]/(mass[i]+mass[j]))
                interaction_energy = .5*self.stiffness*np.sum(np.maximum(overlap, 0.)**2)
            pair = fn[:, None]*normal + ft[:, None]*tang
            forces = mass[:, None]*G
            moment = np.zeros(n)
            np.add.at(forces, i, pair)
            np.add.at(forces, j, -pair)
            np.add.at(moment, i, np.einsum("ij,ij->i", quarter(ri), pair))
            np.add.at(moment, j, -np.einsum("ij,ij->i", quarter(rj), pair))
            rot = rotation(angle)
            outward = self.sides.copy()
            outward[2] = [0., -1.]
            outward[3] = [0., 1.]
            local = p@rot.T
            wall_overlap = local@outward.T-self.side_offsets+radius[:, None]
            inward = -outward@rot
            tangent = quarter(inward)
            # Use a single common contact point for particle and shell torques.
            lever = -(radius[:, None]-wall_overlap/2)[:, :, None]*inward
            interface = p[:, None]+lever
            slip = v[:, None]+spin[:, None, None]*quarter(lever)-rate*quarter(interface)
            wn = np.einsum("nki,ki->nk", slip, inward)
            wt = np.einsum("nki,ki->nk", slip, tangent)
            wf, ws, wl = self.contacts(wall_overlap, wn, wt, mass[:, None])
            wall = wf[:, :, None]*inward + ws[:, :, None]*tangent
            forces += wall.sum(axis=1)
            moment += np.einsum("nki,nki->n", quarter(lever), wall)
            arm = -np.einsum("nki,nki->", quarter(interface), wall)
            heat = loss.sum()+wl.sum()
            elastic_energy = interaction_energy + .5*self.stiffness*np.sum(np.maximum(wall_overlap, 0.)**2)
            kinetic = .5*np.sum(mass[:, None]*v**2) + .5*self.inertia@(spin**2)
            ep = -mass@(p@G)
            particle_derivative = np.r_[v.ravel(), (forces/mass[:, None]).ravel(), moment/self.inertia]
            contact_count = np.count_nonzero(fn)+np.count_nonzero(wf)
            disk_overlap = 0. if self.fill == "liquid" else float(overlap.max(initial=0.))
            max_overlap = max(disk_overlap, float(wall_overlap.max(initial=0.)))
            if details:
                edges = np.stack((p[i[fn > 0.]], p[j[fn > 0.]]), axis=1)
        else:
            kinetic = ep = 0.
            p = np.empty((0, 2))
            particle_derivative = np.empty(0)
        alpha = (motor+arm+9.81*self.first*np.sin(angle)-BEARING*rate)/self.jbody
        energy = .5*self.jbody*rate**2 + 9.81*self.first*np.cos(angle) + kinetic+ep+elastic_energy
        return (np.r_[rate, alpha, particle_derivative], energy, float(heat), contact_count,
                max_overlap, p, edges, float(arm))
