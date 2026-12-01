"""Uniform rods with absolute angles measured from downward vertical."""
import numpy as np
import casadi as ca


class Plant:
    def __init__(self, n, cart):
        if n not in (1, 2, 3):
            raise ValueError("expected 1–3 links")
        self.n, self.cart = n, bool(cart)
        self.d = d = n + int(cart)
        self.length = np.array([.7, .5, .35])[:n]
        self.mass = np.array([.2, .15, .1])[:n]
        self.limit = 30. if cart else 5.
        self.rail = 2.4
        h = np.tril(np.broadcast_to(self.length, (n, n))).copy()
        np.fill_diagonal(h, self.length / 2)
        H = h.T @ np.diag(self.mass) @ h + np.diag(self.mass * self.length**2 / 12)
        p = h.T @ self.mass
        R = np.eye(n) - np.eye(n, k=-1)
        D = R.T @ np.diag(np.full(n, .001)) @ R
        q = ca.SX.sym("q", d)
        v = ca.SX.sym("v", d)
        u = ca.SX.sym("u")
        th = q[int(cart):]
        M = ca.SX.zeros(d, d)
        for i in range(n):
            for j in range(n):
                M[i+int(cart), j+int(cart)] = H[i,j] * ca.cos(th[i]-th[j])
        if cart:
            M[0, 0] = 1. + sum(self.mass)
            for i in range(n):
                M[0, i+1] = M[i+1, 0] = p[i] * ca.cos(th[i])
        T = ca.mtimes([v.T, M, v]) / 2
        V = ca.dot(ca.DM(9.81*p), 1-ca.cos(th))
        D = ca.diagcat(.04, ca.DM(D)) if cart else ca.DM(D)
        B = ca.DM([1.] + [0.]*(d-1))
        c = ca.jacobian(ca.gradient(T, v), q) @ v - ca.gradient(T, q)
        z = ca.vertcat(q, v)
        rhs = ca.vertcat(v, ca.solve(M, B*u-c-ca.gradient(V, q)-D@v))
        self.f = ca.Function("f", [z, u], [rhs])
        self.jac = ca.Function("linearization", [z, u], [ca.jacobian(rhs,z), ca.jacobian(rhs,u)])
        self.energy = ca.Function("energy", [z], [T+V])
        self.matrix = ca.Function("M", [z], [M])
        self.loss = ca.Function("loss", [z], [v.T@D@v])
        self.goal = np.r_[np.zeros(int(cart)), np.full(n, np.pi), np.zeros(d)]

    def rhs(self, z, u):
        return np.asarray(self.f(z, u)).ravel()
