# Large-deformation flexible inverted pendulum

A cart drives one uniform, inextensible beam through a passive hinge. A
geometrically exact planar centerline admits full rotations and large curvature.
A constrained trajectory optimizer prescribes only the horizontal cart force.
A time-varying feedback law tracks the reference on a separately integrated
plant and damps the beam after upright capture.

![Computed continuum swing-up with signed curvature](animation.svg)

## Variational model

Let $s\in[0,L]$ be material arc length and let $\theta(s,t)$ be the tangent angle
measured from vertical. Then $t(\theta)=(\sin\theta,\cos\theta)$,
$n(\theta)=\partial t/\partial\theta$, and

$$
r(s,t)=x(t)e_x+\int_0^s t(\theta(u,t))\,du .
$$

This kinematic relation enforces $|r_s|=1$ pointwise, and $r(0)=xe_x$.
Curvature is $\kappa=\theta_s$. The model uses a uniform linear mass density
$\rho$, negligible cross-sectional rotary inertia, Euler–Bernoulli bending,
a frictionless base hinge, and Kelvin–Voigt bending dissipation. For
translational drag $d_x$ and damping time $\eta$, the energy and dissipation are

$$
T=\tfrac12 M\dot x^2+\tfrac12\int_0^L\rho |r_t|^2\,ds,
\quad
V=\int_0^L \rho g r_y\,ds+\tfrac12 EI\int_0^L\theta_s^2\,ds,
\quad
\mathcal R=\tfrac12d_x\dot x^2+\tfrac12\eta EI\int_0^L\theta_{st}^2\,ds.
$$

For variations $\delta x,\delta\theta$, the position variation is
$e_x\delta x+\int_0^s n(\theta)\delta\theta\,du$. Hamilton–d'Alembert
therefore gives the cart equation

$$
M\ddot x+d_x\dot x+e_x^T\int_0^L\rho(r_{tt}+g e_y)\,ds=F
$$

and, by exchanging the two spatial integrals and integrating the bending
variation by parts,

$$
\partial_s \mathcal M(s)=n(\theta(s))^T\int_s^L \rho(r_{tt}+g e_y)\,du,
\quad
\mathcal M=EI(\theta_s+\eta\theta_{st}),
\quad \mathcal M(0)=\mathcal M(L)=0.
$$

The integral internal resultant vanishes at the free tip. The base reaction is
$\int_0^L\rho(r_{tt}+g e_y)\,ds$. The outer-fibre bending strain magnitude
is $r_b|\kappa|$. Virtual work using the actual velocity gives
$\dot E=F\dot x-d_x\dot x^2-\eta EI\int_0^L\theta_{st}^2\,ds$.

## Ritz discretization

Use $\theta(s)=a_0+\sum_{k=1}^N a_k\cos(k\pi s/L)$, with generalized coordinates
$q=(x,a_0,\ldots,a_N)$. The constant angle captures the rigid rotation, and the
cosine series is dense in the angle energy space $H^1(0,L)$. Its derivative
vanishes at both ends, so each truncation respects the moment-free conditions.
With $J=\partial r/\partial q$ and
$c=-\int_0^s t(\theta)\theta_t^2\,du$, the discrete equations are

$$
H(q)\ddot q=F e_1-Kq-D\dot q-\int_0^L\rho J^T(c+g e_y)\,ds,
\qquad
H=M e_1e_1^T+\int_0^L\rho J^TJ\,ds.
$$

Orthogonality gives $K_{a_ka_k}=EI L(k\pi/L)^2/2$. The damping matrix is
$D=d_xe_1e_1^T+\eta K$. Positive translated mass and linearly independent
trigonometric angle modes make $H$ positive definite for each finite
truncation. Setting $N=0$ yields the exact uniform rigid rod with
base inertia $mL^2/3$. The centerline, inertia and gravity use nested
Gauss–Legendre quadrature. There is zero extension in the kinematics even
when the beam folds. Shear, extension, self-contact and material yield are
outside this planar beam model.

| Parameter | Value |
| --- | ---: |
| Beam length and mass | 0.65 m, 0.24 kg |
| Cart mass and drag | 0.72 kg, 0.11 N·s/m |
| Bending stiffness | 0.11, 0.18 or 0.32 N·m² |
| Outer-fibre distance | 4 mm |
| Kelvin–Voigt damping time | 3 ms |

## Control and constraints

The 1.70 s references use Hermite–Simpson collocation with exact hanging and
upright rest endpoints. For nodal states $z_i$ and force $u_i$, the interval
midpoint is $(z_i+z_{i+1})/2+h(f_i-f_{i+1})/8$. The update residual uses
Simpson integration of the autonomous nonlinear dynamics with linearly
interpolated force. IPOPT minimizes Simpson-integrated
$\sqrt{(F\dot x)^2+0.20^2}$ plus a force slew penalty. The bending-penalized
variant adds a sampled integral of $3\sum_{k\ge1}(k\pi a_k/L)^2$.
Feasible solutions are local. The optimizer rejects a transcription constraint
residual above $3\times10^{-6}$.

The sampled optimization budgets retain margin against 24 N force, 1.2 m
travel, 3.2 m/s speed, 70 W mechanical power, 5 m⁻¹ curvature (2% outer-fibre
strain), 3.3 N·m section moment and 20 N hinge load. The independent
integration monitors the physical limits at finer time and spatial samples.
The replay controller clips force and power at the actual budgets, including
after an impulse. The reported work is $\int |F\dot x|dt$ before regeneration.

The feedback uses the discrete Riccati recursion
$P_i=Q+A_i^TP_{i+1}(A_i-B_iK_i)$ with
$K_i=(R+B_i^TP_{i+1}B_i)^{-1}B_i^TP_{i+1}A_i$. Each $A_i,B_i$ comes from the
matrix exponential of the frozen linearization with zero-order held input.
A discrete algebraic Riccati solution at upright provides the terminal
cost and governs post-capture balance. The replay evolves the full
nonlinear model with feedback around a Hermite-interpolated reference.
Replay stiffness and spectral order can differ from the controller model.

## Results

At the common 1.70 s deadline, elastic-aware control stores more bending
energy and uses 2.3% less absolute cart work than the bending-penalized
controller on the same beam. The time integral of released bending energy
is 0.0442 J for elastic-aware control and 0.0279 J for bending-penalized
control. The rigid comparison and the stiffness sweep
show that the benefit depends on the controller and the stiffness. The
bending energy is recovered through the distributed inertial and gravitational
coupling. The simulations do not isolate every contribution to net cart work.

| Design | Absolute cart work (J) | Peak curvature (m⁻¹) | Peak bending energy (J) |
| --- | ---: | ---: | ---: |
| Rigid uniform rod | 4.611 | 0 | 0 |
| Elastic-aware, 0.18 N·m² | 4.590 | 0.622 | 0.00992 |
| Bending-penalized, 0.18 N·m² | 4.698 | 0.555 | 0.00770 |
| Stiffer, 0.32 N·m² | 4.569 | 0.336 | 0.00482 |

The elastic-aware controller handles an impulse at 0.82 s of +0.60 rad/s
in rigid rotation and −0.42 rad/s in the first flexible coordinate. At
3.60 s the rigid-angle error is 0.23°. Peak force is 17.58 N and peak power
28.51 W, both within the allowed budget. The
[experiment data](results.json) give corresponding open-loop failure
cases and larger kicks. These are finite trajectories.

For the hanging fixed-cart eigenproblem, the first bending frequency
moves from 4.5298 Hz with one bending mode to 4.4668 Hz with six.
The force and feedback planned on three modes retain capture on four,
five and six-mode plants. Absolute work changes by less than 0.001 J
over these replays, while peak curvature changes by several percent.
The controller tracks the dominant modes more accurately than it predicts
the largest local bending strain.

### Recovery from substantial bending

The same swing-up feedback was replayed from hanging rest with the first
cosine bending mode initialized at ±0.45 or ±0.55 rad, with all velocities
zero. The latter corresponds to an end-to-end tangent-angle difference of
1.10 rad (63.0°). All eight combinations of initial bend and stiffness
(0.18 or 0.11 N·m²) satisfy the original actuator and structural budgets and
recover to upright by 3.60 s. The nominal 0.18 N·m², +0.55 rad case reaches
2.805 m⁻¹ curvature and 1.122% outer-fibre strain, stores up to 0.207 J of
bending energy, and ends with a 0.0324° rigid-angle error. The corresponding
cart work is 7.170 J. These are disturbed-initial-state replays, not a
matched-energy comparison or evidence that bending improves swing-up efficiency.

![Computed recovery from a substantially pre-bent beam](bent-animation.svg)

The full eight-case table is in [results.json](results.json) under
`prebent_recovery`; `tools/make_artifacts.py` reproduces it.

## Run the lab

[Open the HTML replay](web/index.html) to compare the stored trajectories
and examine the tip path, modal amplitudes and material strain. To run a
new replay or refit the reference for a different stiffness, start the local
solver and open [the live lab](http://127.0.0.1:8764/web/).

```sh
python -m pip install -r requirements.txt
OPENBLAS_NUM_THREADS=1 python server.py
```

```sh
OPENBLAS_NUM_THREADS=1 python -m unittest discover -s tests -v
OPENBLAS_NUM_THREADS=1 python tools/make_artifacts.py
OPENBLAS_NUM_THREADS=1 python tools/refit.py flexible --output /tmp/flexible-reference.json
```

The reference was computed with CasADi 3.8.2, SciPy 1.17.0 and NumPy 2.3.5.
The motion replay uses adaptive DOP853 and the test suite cross-checks
that path with RK45, NumPy dynamics against the independent symbolic
implementation, the centerline against adaptive spatial quadrature, and
the energy identity against finite differences. The continuous angle
description follows standard geometrically exact planar beam kinematics.
See [A Concise and Geometrically Exact Planar Beam Model for Arbitrarily
Large Elastic Deformation Dynamics](https://pmc.ncbi.nlm.nih.gov/articles/PMC8208887/).
