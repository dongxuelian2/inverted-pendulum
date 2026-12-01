# Three-dimensional spherical inverted pendulum

A cart moves in the horizontal plane and carries a pendulum whose direction
evolves on the sphere. The study compares a single-axis policy and genuinely
spatial trajectories under the same endpoints and actuator budgets. A
separate upright segment tracks a two-dimensional curve and changes the
heading of the cart velocity repeatedly.

![Computed three-dimensional swing-up and cart tracking](animation.svg)

## Global nonlinear model

Let $p\in\mathbb R^2$ be cart position, $v=\dot p$, $n\in S^2$ the direction
from the pivot to the bob, and $w=\dot n$, with $n^Tw=0$. Let $S$ insert a
horizontal vector into $\mathbb R^3$, $e_z$ be upward and
$P_n=I-nn^T$. Body position is $Sp+Ln$. For cart mass $M$, bob mass $m$,
cart drag $b$ and angular drag $d$, the energy and dissipation are

$$
T=\tfrac12(M+m)|v|^2+mL v^T S^Tw+\tfrac12mL^2|w|^2,\qquad
V=mgL n_z,\qquad
\mathcal R=\tfrac12 b|v|^2+\tfrac12d|w|^2.
$$

Horizontal force balance gives
$(M+m)\ddot p=F-bv-mL S^T\ddot n$. Projecting the bob equation, and using
$n^T\ddot n=-|w|^2$, yields

$$
\ddot n=-|w|^2n-L^{-1}P_n(g e_z+S\ddot p)-\alpha w,\qquad
\alpha=d/(mL^2).
$$

Their Schur complement is

$$
\left(M I_2+m(S^Tn)(S^Tn)^T\right)\ddot p
=F-bv+mS^T\bigl(P_n g e_z+L|w|^2n+L\alpha w\bigr).
$$

Both axes are coupled by the rank-one inertia term and the tangent projector.
The matrix is positive definite for every orientation, including both poles.
The normal multiplier does no work, giving
$\dot E=F^Tv-b|v|^2-d|w|^2$. The verification integrates absolute drive
work, signed work, dissipated energy and path length separately.

The action of any $Q\in SO(2)$ rotates $p,v,F$ by $Q$ and the horizontal
components of $n,w$ by the same $Q$, leaving all equations and scalar
mechanical costs invariant. It gives a rotated swing-up or disturbance
solution for any azimuth when the workspace rotates with it. A fixed
world ellipse restricts this symmetry to rotations that preserve the ellipse.
Exact hanging rest has no azimuth. The forcing determines the initial
swing direction, and transverse initial offsets select a direction explicitly.

| Parameter | Value |
| --- | ---: |
| Cart and bob masses | 0.74 kg and 0.23 kg |
| Pendulum length | 0.52 m |
| Cart and angular drag | 0.09 N·s/m and 0.003 N·m·s |
| Peak force norm, speed norm and mechanical power | 19 N, 2.8 m/s, 47 W |
| Wide workspace semiaxes | 1.02 m and 1.02 m |
| Restricted workspace semiaxes | 0.25 m and 0.94 m |

## Constrained planning and geometric feedback

The planner uses the chart
$n(\theta,\phi)=(\sin\theta\cos\phi,\sin\phi,\cos\theta\cos\phi)$
for each continuous planned segment. It allows a full rotation in $\theta$
and bounds $|\phi|$ away from the chart pole. With columns
$J=\partial n/\partial(\theta,\phi)$, it computes $w=J\dot a$,
subtracts the convective term $\dot J\dot a$ from the global acceleration,
and obtains chart acceleration by solving the two-dimensional tangent
metric equation. The chart is confined to planning and the reference
linearization. The verification integrator evolves the global vector
model and removes floating-point normal drift at integration boundaries.

Hermite–Simpson collocation enforces the nonlinear dynamics and common
rest endpoints $p(0)=(0,0)$, $p(t_f)=(0.20,0)$, with $n$ moving from down
to up. Planar optimization imposes the invariant meridian and one force
component. The spatial solve uses both. The cost is a smoothed absolute
drive-work integral plus force magnitude and slew regularization. Nodes
and midpoints constrain an ellipse, the cart speed and mechanical power.
An elliptical design margin and force reserve leave room for tracking.
The stored candidates were found by IPOPT with distinct planar and
rotated initialization paths. A failed solve is evidence about the
tested search and initialization.

Time-varying Riccati feedback uses the exact discrete transition of each
frozen chart linearization. To evaluate its error on $S^2$, the controller
projects the orientation difference into $T_{n_r}S^2$ and parallel
transports the measured angular velocity to the reference direction.
For nearby $n,n_r$, the transport is
$w-(w^Tn_r)(n+n_r)/(1+n^Tn_r)$. The chart velocity error subtracts the
linear connection term from the Christoffel symbols
$\Gamma^\theta_{\theta\phi}=\Gamma^\theta_{\phi\theta}=-\tan\phi$ and
$\Gamma^\phi_{\theta\theta}=\sin\phi\cos\phi$. The denominator is bounded
away from zero near antipodal errors. The terminal algebraic Riccati
gain stabilizes the upright reference. Command clipping uses the actual
vector force norm and actual mechanical power.

For tracking, a second constrained transcription starts and ends upright.
It follows a sine-windowed two-axis curve around the endpoint while using
the full dynamics to schedule the lean and force. This allows a dynamically
feasible reference with the intended change of direction. The controller
tracks this second reference after the initial recovery interval.

## Benchmarks

| Geometry and control | Swing deadline (s) | Absolute swing work (J) | Cart path length (m) |
| --- | ---: | ---: | ---: |
| Wide, planar | 2.10 | 5.003 | 1.642 |
| Wide, spatial | 2.10 | 4.862 | 1.950 |
| Restricted, planar | 1.70 | 14.291 | 1.631 |
| Restricted, spatial | 1.70 | 5.197 | 1.869 |
| Restricted, faster spatial candidate | 1.55 | 5.238 | 1.841 |

All rows use the same mechanical plant and actuator limits. The restricted
spatial solution cuts work by 63.6% at the common deadline while traveling
farther. It can use lateral range for the angular excursion and reserve
the narrow direction for terminal positioning. A 1.55 s plan fits the
same workspace and solver budgets. The tested planar search at 1.55 s
failed residual acceptance. The quoted improvement compares feasible
local solutions.

A transverse 0.45 rad/s scale velocity kick during swing-up results in
0.07° final tilt with spatial feedback and 65.9° with the strict planar
policy. The restricted spatial swing-up and subsequent 5 s cart trajectory
recover from the same kick and follow the requested two-axis curve within
1.5 cm peak error. Energy, constraint and sensitivity results for the
rotated and perturbed scenarios appear in [results.json](results.json).

## Run the lab

[Open the 3D replay](web/index.html) and orbit the cart, its force vector
and the measured tip and cart paths. Open [the local solver](http://127.0.0.1:8766/web/)
after starting the server to change heading, length or disturbance, or to
fit a new trajectory.

```sh
python -m pip install -r requirements.txt
OPENBLAS_NUM_THREADS=1 python server.py
```

```sh
OPENBLAS_NUM_THREADS=1 python -m unittest discover -s tests -v
OPENBLAS_NUM_THREADS=1 python tools/make_artifacts.py
```

The computed references use SciPy 1.17.0, NumPy 2.3.5 and CasADi 3.8.2.
The tests compare chart and ambient accelerations, test exact rotational
equivariance, cross-check adaptive DOP853 and RK45 replays, and check
energy, pointwise norm and tangent constraints, recovery and the
restricted-workspace comparison.
