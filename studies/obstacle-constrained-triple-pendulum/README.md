# Obstacle-constrained triple pendulum

## Problem

Three rigid links form a planar serial pendulum with a fixed base. Only the base joint is actuated in the initial model. The task is to move from the downward equilibrium to the upright configuration and stabilize it in a bounded workspace with obstacles and actuator constraints.

## Model conventions

Use relative joint angles $q=(q_1,q_2,q_3)^\mathsf T$ and state $(q,\dot q)$. With downward vertical as zero, the downward configuration is $(0,0,0)$ and the upright configuration is $(\pi,0,0)$.

The intended nonlinear model is

$$
M(q)\ddot q+C(q,\dot q)\dot q+g(q)+f(q,\dot q)=Bu,\qquad B=(1,0,0)^\mathsf T.
$$

Here $M$ is the inertia matrix, $C$ represents velocity coupling, $g$ is gravity, and $f$ represents joint dissipation. The full Lagrangian derivation must specify lengths, masses, inertias, damping and units and be checked against an independent numerical implementation.

## Constraints

For link geometry $S(q)$ and obstacle set $O$, define

$$
\mathcal C_{\rm free}=\{q:S(q)\cap O=\varnothing\}.
$$

The input is bounded by $|u|\le\tau_{\max}$. Joint limits, velocity limits and a finite transition duration may also apply. Path connectivity in the collision-free configuration space is a necessary geometric condition, but does not imply dynamical reachability.

The study covers configuration-space connectivity and symmetry, constrained energy transfer, reachability, and the trade-off between transition time, peak torque and control effort. Numerical results should include independent integration checks, step refinement, collision-detection accuracy and reproducible failure cases.

## Status

Problem definition and model conventions established. Full dynamics, theoretical bounds, optimization, and interactive demonstration have not yet been implemented.
