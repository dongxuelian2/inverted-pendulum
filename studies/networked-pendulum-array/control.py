"""PBH diagnostics, modal feedback and clustered torque allocation."""
import numpy as np
from scipy.linalg import eigh, eigvalsh, solve_continuous_are

from model import DAMPING, GRAVITY, STIFFNESS, laplacian

TORQUE_LIMIT = 32.


def modal_test(n, edges, nodes):
    values, vectors = eigh(STIFFNESS*laplacian(n, edges))
    unstable = np.flatnonzero(values <= GRAVITY+1e-10)
    blocked = 0
    worst = 1.
    for value in np.unique(np.round(values[unstable], 9)):
        group = np.flatnonzero(np.abs(values-value) < 2e-8)
        observation = vectors[np.ix_(nodes, group)]
        singular = np.linalg.svd(observation, compute_uv=False)
        rank = int(np.count_nonzero(singular > 1e-9))
        blocked += len(group)-rank
        worst = min(worst, singular[-1] if rank == len(group) else 0.)
    return values, vectors, len(unstable), blocked, worst


def even_layout(n, kind, spacing=3):
    if kind == "grid":
        width = int(np.sqrt(n))
        return np.array([i for i in range(n) if (i//width+i%width) % spacing == 1])
    return np.arange(1, n, spacing)


class Feedback:
    def __init__(self, n, edges, nodes, inertia, method):
        self.nodes, self.method = nodes, method
        stiffness = GRAVITY*np.eye(n) - STIFFNESS*laplacian(n, edges)
        self.gain, self.basis = None, None
        if method == "central":
            a = np.block([[np.zeros((n, n)), np.eye(n)],
                          [stiffness/inertia[:, None], -np.diag(DAMPING/inertia)]])
            b = np.zeros((2*n, len(nodes)))
            b[n+nodes, np.arange(len(nodes))] = 1/inertia[nodes]
            penalty = np.diag(np.r_[np.full(n, 50.), np.full(n, 4.)])
            self.gain = b.T @ solve_continuous_are(a, b, penalty, .32*np.eye(len(nodes))) / .32
        if method == "modal":
            if not np.allclose(inertia, inertia[0]):
                raise ValueError("The decoupled modal controller assumes identical inertias")
            mode, vectors = eigh(stiffness)
            selected = mode > -7.
            eig, self.basis = mode[selected], vectors[:, selected]
            n_modes = len(eig)
            a = np.block([[np.zeros((n_modes, n_modes)), np.eye(n_modes)],
                          [np.diag(eig/inertia[0]), -np.eye(n_modes)*DAMPING/inertia[0]]])
            b = np.vstack((np.zeros((n_modes, len(nodes))), self.basis[nodes].T/inertia[0]))
            q = np.diag(np.r_[np.full(n_modes, 50.), np.full(n_modes, 4.)])
            self.gain = b.T @ solve_continuous_are(a, b, q, .32*np.eye(len(nodes))) / .32
        # Each motor owns a nearest-neighbor cluster in graph distance.
        distance = np.full((n, n), n, dtype=int)
        np.fill_diagonal(distance, 0)
        distance[edges[:, 0], edges[:, 1]] = distance[edges[:, 1], edges[:, 0]] = 1
        for k in range(n):
            distance = np.minimum(distance, distance[:, k, None]+distance[None, k, :])
        owner = np.argmin(distance[nodes], axis=0)
        self.cluster = (np.arange(len(nodes))[:, None] == owner)
        self.count = self.cluster.sum(axis=1)

    def balance(self, angle, speed):
        if self.basis is not None:
            return -self.gain @ np.r_[self.basis.T@angle, self.basis.T@speed]
        if self.gain is not None:
            return -self.gain @ np.r_[angle, speed]
        return -63*angle[self.nodes]-10*speed[self.nodes]

    def launch(self, t, angle, speed, offset):
        # Feedback on cluster mean energy of a finite-amplitude rotation.
        mean = (self.cluster @ angle)/self.count
        rate = (self.cluster @ speed)/self.count
        # A periodic energy pump is combined with a phase reference to
        # synchronize the clusters during passage through the separatrix.
        phase = np.clip((t-offset)/2.5, 0., 1.)
        phase_rate = np.where((phase > 0) & (phase < 1), 1/2.5, 0.)
        target = np.pi*(1-phase**3*(10-15*phase+6*phase**2))
        target_rate = -30*np.pi*phase**2*(1-phase)**2*phase_rate
        return self.count*(-GRAVITY*np.sin(target) + 16*(target-mean)
                           + 5*(target_rate-rate))


def grounded_margin(n, edges, nodes):
    """Static collocated feedback can stabilize iff this margin is positive."""
    passive = np.setdiff1d(np.arange(n), nodes)
    stiffness = STIFFNESS*laplacian(n, edges)
    return float(eigvalsh(stiffness[np.ix_(passive, passive)], subset_by_index=[0, 0])[0]-GRAVITY)
