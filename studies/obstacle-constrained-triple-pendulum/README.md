# Obstacle-constrained triple pendulum

Three planar rigid links swing from hanging rest to upright inside three bounded obstacle layouts. Only the base joint receives a commanded torque. The study includes a nonlinear trajectory optimizer, sampled feedback, continuous checks on the simulated motion and a live SVG laboratory.

![Animated optimized reference trajectories](animation.svg)

The looping SVG shows the three stored optimized references with cubic Hermite interpolation of the position and velocity knots. The live laboratory below computes and verifies closed-loop rollouts independently.

## Run the lab

Run these commands from the repository root on Linux or macOS.

```bash
cd studies/obstacle-constrained-triple-pendulum
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
python -m triple_pendulum serve
```

Use Python 3.11–3.13. On Windows PowerShell activate with `.\.venv\Scripts\Activate.ps1` or call the virtual environment's Python directly. Open the local lab at the address printed by the server. The lab solves the selected scene and animates the integrated motion. Change the swing duration, torque cap, obstacle radii, chamber width, impulse, transcription or feedback mode and press **Solve and verify** to compute a new run. Use the slider or click a chart to inspect a time, and export JSON to retain the parameters, reference, simulated frames and audit. [Open the default local lab](http://127.0.0.1:8765).

The Python API also accepts a custom `Plant` in `solve_experiment` and a custom `Scene` in `optimize` and `rollout`. The web server listens on loopback.

## Dynamics

The base is fixed at the origin. The coordinate $q_i$ is an unwrapped relative angle in radians measured from downward vertical for the base and from the parent link otherwise. Positive absolute angles tilt to the right. All lengths are in m, masses in kg, torques in N·m and time in s. Each link is a uniform rigid rod with center of mass at half length and center-of-mass inertia $I_i=m_i l_i^2/12$.

| Link | Length | Mass | Viscous damping (N·m·s/rad) |
| --- | ---: | ---: | ---: |
| Base | 0.36 | 0.65 | 0.025 |
| Middle | 0.30 | 0.42 | 0.014 |
| Tip | 0.24 | 0.27 | 0.008 |

Let $L$ be the lower-triangular matrix of ones, $\theta=Lq$, $\omega=L\dot q$ and $e(\theta)=(\sin\theta,-\cos\theta)^\mathsf T$. The center of mass of rod $k$ is $r_k=\sum_i h_{ki}e(\theta_i)$, where $h_{ki}=l_i$ for $i<k$, $h_{kk}=l_k/2$, and $h_{ki}=0$ for $i>k$. Write
$
H_{ij}=\sum_k m_k h_{ki}h_{kj}+\delta_{ij}I_i
$
and $G_i=9.81\sum_k m_k h_{ki}$. The energies are

$$
K=\tfrac12\sum_{ij}H_{ij}\cos(\theta_i-\theta_j)\omega_i\omega_j,\qquad
V=\sum_i G_i(1-\cos\theta_i).
$$

The Euler–Lagrange equations in the relative coordinates are

$$
M(q)\ddot q+L^\mathsf T c(\theta,\omega)+L^\mathsf T(G\odot\sin\theta)+D\dot q
= (1,0,0)^\mathsf T u,
$$

where $M=L^\mathsf T[H_{ij}\cos(\theta_i-\theta_j)]L$ and $c_i=\sum_j H_{ij}\sin(\theta_i-\theta_j)\omega_j^2$. The constant $D$ is the diagonal matrix of the listed damping coefficients. The translational energy is a sum of squared Cartesian velocities, and the positive rotational inertias make $M$ positive definite in every configuration. Both the resting state $q=0$ and the branches $q=(\pm\pi,0,0)$ have equilibrium input zero at rest.

The power balance is $\dot K+\dot V=u\dot q_1-\dot q^\mathsf T D\dot q$. For a rest-to-rest swing without an external impulse, $T\ge 2\sum_i G_i/(u_{\max}\dot q_{1,\max})$ is a necessary energy–time bound. The wall constraint alone blocks a straight rigid rotation in both directions in each preset. The links must bend and move energy through the passive joints.

## Geometry and constraints

Each rod occupies a capsule of radius 12 mm around its complete centerline segment. The scene consists of a rectangle and closed circular obstacles. Wall clearance uses the extrema of the two capsule endpoints. Circle clearance uses the exact closest point on each link segment. Self clearance uses the distance between the first and third centerlines minus two radii, including segment crossings. The two adjacent link pairs share ideal pin joints and are modeled with axial spacing at those joints. Collision checks cover all link–environment pairs and the nonadjacent pair. Obstacles are exclusion constraints in a rigid-body model without contact forces.

All presets bound $|q|$ componentwise by $(3.9,2.70,2.70)$ rad. Staggered posts and Offset gates use $|\dot q|\le(15,23,25)$ rad/s and $|u|\le12$ N·m. Keyhole bend uses $(15,24,28)$ rad/s and $|u|\le13$ N·m. Exact wall and obstacle coordinates are in [the scene definitions](triple_pendulum/geometry.py). Touching an obstacle or wall has zero geometric margin.

## Planning and control

- **Trajectory optimization.** Hermite–Simpson direct collocation and RK4 multiple shooting are separate transcriptions of the same state and piecewise-linear scalar input. SLSQP enforces dynamic defects, endpoint rest states, nodal bounds and path constraints at nodes and quarter-interval samples. Local block derivatives use complex steps for dynamics and central differences for geometry. A feasibility restoration pass minimizes change from the initial guess. Effort polishing minimizes the integral of squared normalized torque with a small squared-slew term. A feasible candidate is retained if polishing stalls or the polished run fails verification. The default hybrid method uses collocation for initialization and multiple shooting with ten RK4 substeps per interval for accuracy. [Kelly, direct collocation tutorial](https://doi.org/10.1137/16M1062569).
- **Seed and replanning.** The small JSON files in [seeds](seeds/) hold computed reference knots. Each solve transcribes the current task and runs the optimizer and nonlinear integrator. `--cold` starts from an analytic angle guess and attempts wall and obstacle-radius continuation. The searches are local and bounded. Exhausting a search budget reports that no validated trajectory was found. Exact endpoint collisions are diagnosed separately.
- **Swing-up feedback.** A discrete Riccati recursion along the integrated reference gives time-varying LQR gains. The default controller applies partial feedback linearization at each sample. Since $\ddot q_1=f_1(x)+b_1(x)u$ and $b_1=(M^{-1})_{11}>0$, the motor can set the base acceleration before saturation. The desired acceleration is the nominal acceleration plus the linearized, closed-loop correction. This preserves the local LQR gain while compensating for nonlinear drift and input gain at the current state. The two passive acceleration equations always follow the plant. [Tedrake, linear quadratic regulators and trajectory stabilization](https://underactuated.mit.edu/lqr.html).
- **Upright feedback.** At the prescribed terminal time the controller switches to the discrete upright gain. Corrections are updated at intervals of at most 15 ms and held between samples while the nominal torque is interpolated. The combined command is clipped to the scene limit. The unsaturated sampled equilibrium has spectral radius approximately 0.939, giving local exponential stability for this model. In the open-loop swing-up comparison, the same upright feedback is enabled after the same terminal time.
- **Disturbance.** A generalized impulse $J(1,-0.25,0.12)^\mathsf T$ changes velocity by $M(q)^{-1}$ times that impulse. The default $J=0.003$ N·m·s is applied 0.36 s into balance. The alternative timing injects it at the sample nearest 60% of the swing duration. The impulse is external to the motor.

## Numerical verification

The verification integrates the exact nonlinear RHS with adaptive DOP853, independently of the transcription. A node-reset replay measures the physical-unit local defects. The closed-loop simulation integrates continuously from hanging rest with sample-time feedback and splits at input breakpoints. Bernstein coefficient hulls bound relative joint angle and speed over every accepted dense-output polynomial. For collision, the hull also bounds the change in each absolute angle away from the interval midpoint. Multiplying by link lengths bounds each endpoint displacement. Distance is Lipschitz under this segment motion, so subtracting the displacement bound from the midpoint gap gives a lower clearance bound. Subdivision tightens the calculation, and nonpositive bounds prevent a passing result. The torque bound follows directly from saturation.

The bounds apply to the continuous numerical interpolant in floating-point arithmetic. DOP853 tolerance refinement checks sensitivity to integration error. The acceptance conditions include positive continuous geometry and state margins and, throughout the final 0.30 s, joint errors below 0.015 rad and speeds below 0.035 rad/s. This establishes passing numerical examples and local equilibrium stability. Reachability claims are limited to the tested numerical cases.

### Reproduce the results

```bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
python -m unittest discover -s tests -v
python -m triple_pendulum solve --scene slalom --output /tmp/slalom.json
python -m triple_pendulum solve --scene gates
python -m triple_pendulum solve --scene keyhole
python -m triple_pendulum solve --scene slalom --method collocation
python -m triple_pendulum solve --scene slalom --cold --direction positive
python -m triple_pendulum solve --scene slalom --method shooting --duration 2.45 --obstacles 1.04 --kick-phase swing
python -m triple_pendulum solve --scene slalom --kick-phase swing --controller tvlqr
python -m triple_pendulum solve --scene slalom --kick-phase swing --controller feedforward
python tools/make_preview.py /tmp/slalom.json preview.svg
PYTHON=python node tools/make_animation.js
```

The default trials use the 3 mN·m·s balance impulse. Both feedback modes recover from a 3 mN·m·s swing-phase impulse in Staggered posts. The open-loop swing-up baseline fails the same test with the torque still clipped. Both pure collocation and cold continuation also solve Staggered posts. Multiple shooting reduces the local replay speed defect substantially. The independent tests also cover Cartesian inverse dynamics, power balance with damping, RK4 step convergence, continuous collisions between sample times, tracking at tighter DOP853 tolerances, and replanning with changed geometry and duration.

| Preset | Swing time | Upright branch | Continuous environment clearance ≥ | Peak motor torque ≤ |
| --- | ---: | ---: | ---: | ---: |
| Staggered posts | 2.4 s | $+\pi$ | 1.8 mm | 8.7 N·m |
| Offset gates | 2.4 s | $-\pi$ | 1.5 mm | 6.8 N·m |
| Keyhole bend | 2.8 s | $-\pi$ | 1.5 mm | 9.1 N·m |

Across the default multiple-shooting runs, maximum local replay errors are below $2\times10^{-5}$ rad and $4\times10^{-4}$ rad/s. The last 0.30 s stays within 0.001 rad and 0.0031 rad/s of upright rest after the balance impulse. The CLI exits with code 0 for a passing rollout, 1 for a rollout that fails validation and 2 for invalid input or no validated plan.
