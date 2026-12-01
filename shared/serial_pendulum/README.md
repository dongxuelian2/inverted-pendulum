# Classical serial-pendulum model

The single-input model covers a fixed pivot actuated by torque and a translating cart actuated by horizontal force. All downstream joints are passive; every cart-mounted hinge is passive. Rods are uniform, rigid, ideal-pin connected, and may occupy different parallel planes, so no self-contact or collision is modeled. Angles are absolute and measured from downward vertical. This differs from the original single cart-pole's upright-zero convention.

For link lengths \(l_i\), masses \(m_i\), and absolute angles \(\theta_i\), define \(h_{ki}=l_i\) for \(i<k\), \(h_{kk}=l_k/2\), and zero otherwise. With \(e_i=(\sin\theta_i,-\cos\theta_i)\), the center of mass of link \(k\) is \(r_k=(x,0)+\sum_i h_{ki}e_i\). Omit \(x\) on a fixed base. Set \(H=h^\mathsf{T}\operatorname{diag}(m)h+\operatorname{diag}(m_i l_i^2/12)\), \(p=h^\mathsf{T}m\).

The absolute-angle mass matrix is \(M_{\theta_i,\theta_j}=H_{ij}\cos(\theta_i-\theta_j)\). For a cart add \(M_{xx}=M_c+\sum m_i\) and \(M_{x,\theta_i}=M_{\theta_i,x}=p_i\cos\theta_i\). The energies are

$$
T=\tfrac12\dot q^\mathsf{T}M(q)\dot q,\qquad V=g\sum_i p_i(1-\cos\theta_i).
$$

Let \(R\theta=(\theta_1,\theta_2-\theta_1,\ldots)\). The viscous damping matrix is \(D_\theta=R^\mathsf{T}\operatorname{diag}(d_i)R\), with cart damping appended when relevant. Euler–Lagrange yields

$$
M(q)\ddot q+\frac{\partial}{\partial q}\left(\frac{\partial T}{\partial\dot q}\right)\dot q-\frac{\partial T}{\partial q}+\nabla V+D\dot q=B u,\quad B=(1,0,\ldots,0)^\mathsf{T}.
$$

The matrix is positive definite because the translational kinetic energy is nonnegative and each rod has positive center-of-mass rotational inertia (and the cart has positive mass). Power balance: \(\dot E=u\dot q_1-\dot q^\mathsf{T}D\dot q\). The actuator is a torque on a fixed base and a horizontal force on a cart. The exact resting equilibria are all-down and all-up; the goal uses \(\theta_i=\pi\), zero velocity, and zero cart position.

Parameters: lengths 0.70, 0.50, 0.35 m; masses 0.20, 0.15, 0.10 kg (prefixes for lower orders); gravity 9.81 m/s²; all joint damping 0.001 N·m·s/rad; cart mass 1 kg and damping 0.04 N·s/m. Input limits: 5 N·m fixed base, 30 N cart. Rail ±2.4 m. Nodal velocity bounds: 30 rad/s or m/s in the appropriate coordinate. Angle branch bounds at nodes ±4π.

## Planning and verification

Hermite–Simpson collocation with piecewise-linear input imposes exact rest endpoints, nodal bounds and midpoint cart bounds. Minimize normalized squared actuation plus a small normalized input-difference penalty; this is a local numerical optimization, not a minimum-time or minimum-work proof. CasADi differentiates the full nonlinear dynamics; IPOPT starts from a deterministic smooth guess, including a cart oscillation.

A time-varying discrete Riccati recursion uses frozen linearizations with zero-order-hold discretization and an upright discrete algebraic Riccati terminal gain. It adds sampled state feedback to the interpolated planned command. All input is saturated. The nominal horizon is four seconds plus three seconds of upright balance; 100 intervals except the three-link cart (200). The input-cost weights are 0.02 except the three-link cart (0.3); state weights are 8 for positions and 1 for velocities. The disturbance is a 0.001 N·m·s generalized impulse on the last absolute angle at half the swing time, realized by the mass matrix. Feedforward swing-up can be selected with the same upright feedback at the endpoint.

DOP853 independently integrates the actual nonlinear closed-loop plant and the actuator work, signed work and dissipation. Five audit samples per controller interval check state bounds; the clipped piecewise-linear command also gives an exact input bound on each interval. The final half-second must remain within 0.02 rad or m and 0.05 rad/s or m/s of the desired state. The energy balance includes the impulse's work. Integration tolerance refinement is in the tests. The rail and state checks are sampled numerical checks, not continuous certificates; changing parameters or shortening the horizon may lead to infeasibility or failure. The cart torque and force values have different units and cannot be directly compared; absolute mechanical work is in joules, and is not electrical energy. Controllability ranks of the upright linearizations are full for all six nominal plants.

The browser export is a standalone synchronized replay of the integrated states, including input history and metrics. It is not a browser-side solver.

## README animation

The paired SVGs use nested rigid-body rotation and cart translation transforms, with shape-preserving cubic interpolation between the archived trajectory samples. The display holds the last pose after the four-second swing and fades across the loop reset. The interpolation is for visualization, not an additional dynamic verification. The source samples are retained in `tools/preview-samples.json` for exact reproduction.

To regenerate a preview from a fresh four-second paired solver export, run from the repository root (Node.js 18+):

```bash
export PYTHONPATH=shared OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
python -m serial_pendulum --order 3 --json /tmp/serial-3.json
node shared/serial_pendulum/tools/make_preview.js /tmp/serial-3.json /tmp/serial-3.svg
node --test shared/serial_pendulum/tools/test_preview.js
```
