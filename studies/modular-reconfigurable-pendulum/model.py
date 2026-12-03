"""Five planar links and two supported carriages with an impulse-resolving latch."""
import numpy as np

LENGTH = np.array([.43, .40, .35, .33, .31])
MASS = np.array([.36, .33, .30, .28, .26])
MOUNT = np.diag([2.4, 1.8, 1.8, *(MASS * LENGTH**2 / 12)])
WEIGHT = 9.81
LIMIT = np.array([32., 28., 45., 6., 5.])


def drives(split):
    return np.array([0, 1, 2, 3, 3+split])


def points(q, v, split=2):
    theta, rate = q[3:], v[3:]
    direction = np.array([np.sin(theta), np.cos(theta)]).T
    tangent = np.array([np.cos(theta), -np.sin(theta)]).T
    base = np.array([[q[0], 0.], q[1:3]])
    source = np.zeros((2, 2, 8))
    source[0, 0, 0] = source[1, 0, 1] = source[1, 1, 2] = 1
    center, jac, curvature = [], [], []
    for root, indexes in enumerate((range(split), range(split, 5))):
        p, j, c = base[root], source[root], np.zeros(2)
        for i in indexes:
            dj = np.zeros_like(j)
            dj[:, 3+i] = LENGTH[i] * tangent[i]
            dr = LENGTH[i] * direction[i]
            dc = -dr * rate[i]**2
            center.append(p + dr / 2)
            jac.append(j + dj / 2)
            curvature.append(c + dc / 2)
            p, j, c = p + dr, j + dj, c + dc
    return np.array(center), np.array(jac), np.array(curvature), direction


def mechanical(q, v, split=2):
    center, jac, curvature, _ = points(q, v, split)
    inertia = MOUNT + np.einsum("i,ijk,ijl->kl", MASS, jac, jac)
    gravity = np.array([0., -WEIGHT])
    force = np.einsum("i,ijk,ij->k", MASS, jac, gravity - curvature)
    force[2] -= MOUNT[2, 2] * WEIGHT
    spring = 0.
    drag = .11 * v
    hinges = [(i-1, i) for i in range(1, 5) if i != split]
    for a, b in hinges:
        a, b = a+3, b+3
        delta, speed = q[b]-q[a], v[b]-v[a]
        torque = 23*delta + .30*speed
        force[a] += torque
        force[b] -= torque
        spring += 11.5*delta**2
    loss = drag @ v + .30*sum((v[b+3]-v[a+3])**2 for a, b in hinges)
    energy = .5*v@inertia@v + WEIGHT*(MASS@center[:, 1] + MOUNT[2, 2]*q[2]) + spring
    return inertia, force-drag, energy, loss


def port(q, v, topology, offset=(0., 0.), split=2):
    """Socket pose in the world; insertion compliance fixes a collar offset."""
    j = np.zeros((2, 8))
    j[0, 0] = 1
    p = np.array([q[0], 0.])
    top = 3+split
    c = np.zeros(2)
    if topology == "serial":
        direction = np.array([np.sin(q[3:top]), np.cos(q[3:top])])
        arms = direction*LENGTH[:split]
        p += np.sum(arms, axis=1)
        j[:, 3:top] = np.array([arms[1], -arms[0]])
        c -= arms@(v[3:top]**2)
    else:
        p += [.60, .12]
    angle = q[top-1] if topology == "serial" else 0.
    angle_speed = v[top-1] if topology == "serial" else 0.
    a, b = np.cos(angle), np.sin(angle)
    arm = np.array([[a, b], [-b, a]]) @ offset
    if topology == "serial":
        j[:, top-1] += [arm[1], -arm[0]]
    return p+arm, j, c-arm*angle_speed**2


def latch_constraints(q, v, topology, offset, split=2):
    target, jac, curvature = port(q, v, topology, offset, split)
    constraint = -jac
    constraint[:, 1:3] += np.eye(2)
    return q[1:3]-target, constraint, -curvature


def lock(q, v, topology, split=2):
    target, jac, _ = port(q, v, topology, split=split)
    angle = q[2+split] if topology == "serial" else 0.
    rate = v[2+split] if topology == "serial" else 0.
    error = q[1:3]-target
    if (np.linalg.norm(error) > .009 or np.linalg.norm(v[1:3]-jac@v) > .12
            or abs(q[3+split]-angle) > .12 or abs(v[3+split]-rate) > .55):
        return None
    a, b = np.cos(angle), np.sin(angle)
    offset = np.array([[a, -b], [b, a]]) @ error
    mass = mechanical(q, v, split)[0]
    _, constraint, _ = latch_constraints(q, v, topology, offset, split)
    compliance = np.linalg.solve(mass, constraint.T)
    impulse = -np.linalg.solve(constraint @ compliance, constraint @ v)
    if np.linalg.norm(impulse) > .28:
        return None
    post = v + compliance @ impulse
    return offset, post, impulse, .5*(v@mass@v - post@mass@post)


def dynamics(q, v, force, topology=None, offset=(0., 0.), split=2, collar=None):
    mass, passive, energy, loss = mechanical(q, v, split)
    passive[drives(split)] += force
    acceleration = np.linalg.solve(mass, passive)
    reaction = np.zeros(2)
    if topology:
        gap, jac, curvature = latch_constraints(q, v, topology, offset, split)
        mobility = np.linalg.solve(mass, jac.T)
        if collar is None:
            reaction = np.linalg.solve(jac @ mobility,
                                       -curvature - jac@acceleration - 40*jac@v - 400*gap)
        else:
            # Finite collar flexibility cross-check. This force can store energy
            # and acts through the same measured, physical port Jacobian.
            stiff, damping = collar
            stretch_rate = jac@v
            reaction = -stiff*gap-damping*stretch_rate
            energy += .5*stiff*(gap@gap)
            loss += damping*(stretch_rate@stretch_rate)
        acceleration += mobility @ reaction
    return acceleration, reaction, energy, loss
