# Unequal parallel double inverted pendulum

Two passive rods share one horizontally driven cart. The rods have
different lengths and remain in separate parallel vertical planes. The
study derives the exact degeneracy condition, optimizes single-actuator
swing-up, and compares synchronization, sequential capture and joint
coordination at a common deadline.

![Two unequal rods driven by one cart](animation.svg)

## Nonlinear mechanics and energy

Angles $\theta_i$ are absolute and measured from upward vertical. Let
$q=(x,\theta_1,\theta_2)$, with cart mass $M$, rod masses $m_i$, lengths
$L_i$, first moments $c_i=m_iL_i/2$ and pivot inertias
$J_i=k_i m_iL_i^2$. The nominal rods are uniform, giving $k_i=1/3$.
The mass matrix is

$$
H(q)=
\begin{bmatrix}
M+m_1+m_2 & c_1\cos\theta_1 & c_2\cos\theta_2\\
c_1\cos\theta_1 & J_1 & 0\\
c_2\cos\theta_2 & 0 & J_2
\end{bmatrix}.
$$

From $T=\tfrac12\dot q^TH\dot q$ and
$V=g\sum_i c_i\cos\theta_i$, the Euler–Lagrange equations are

$$
H(q)\ddot q=
\begin{bmatrix}
F-d_x\dot x+\sum_i c_i\sin\theta_i\dot\theta_i^2\\
gc_1\sin\theta_1-\delta J_1\dot\theta_1\\
gc_2\sin\theta_2-\delta J_2\dot\theta_2
\end{bmatrix}.
$$

The only input is $F$. The rods interact through the cart and have no
independent joint actuators. For a physical rod with mass center at
$L_i/2$, $J_i\ge m_iL_i^2/4$, so the translational Schur complement is at
least $M$. This proves positive definiteness. The equilibria are all
pairs with each angle in $\{0,\pi\}$ and arbitrary constant cart position.

The energy identity is
$\dot E=F\dot x-d_x\dot x^2-\delta\sum_iJ_i\dot\theta_i^2$.
The energy relative to each accelerating pivot,
$E_i=J_i\dot\theta_i^2/2+gc_i\cos\theta_i$, satisfies the exact exchange law

$$
\dot E_i=-c_i\cos\theta_i\dot\theta_i\ddot x-\delta J_i\dot\theta_i^2.
$$

The sign of $\cos\theta_i\dot\theta_i$ determines whether a common
acceleration does positive or negative work on each angular coordinate.
The two relative energies omit the translation and kinetic cross terms
of the total mechanical energy.

| Quantity | Value |
| --- | ---: |
| Rod lengths | 0.43 m, 0.77 m |
| Rod masses and cart mass | 0.19 kg, 0.17 kg, 0.84 kg |
| Common normalized angular damping | 0.23 s⁻¹ |
| Cart drag | 0.09 N·s/m |
| Force, absolute travel, speed and power budgets | 23 N, 1.13 m, 3.25 m/s, 68 W |
| Lateral axis spacing and rod radius | 90 mm, 8 mm |

The hinges are laterally offset. Every rod point stays in its hinge's
vertical plane. The centerline distance is at least the plane spacing,
giving 74 mm separation of the rod surfaces for all angles. The visual
projection offsets the pivots to expose both trajectories.

## Controllability and exact degeneracy

The Schur complement gives an invertible state-dependent conversion between
cart force and cart acceleration $a=\ddot x$. For angle signs
$\epsilon_i=\cos\bar\theta_i\in\{+1,-1\}$, linearizing under acceleration
input produces

$$
\ddot x=a,\qquad
\ddot\eta_i+\delta\dot\eta_i-\epsilon_i\rho_i\eta_i
=-\epsilon_i\rho_i a/g,
\qquad
\rho_i=gc_i/J_i.
$$

Using the PBH test, each mechanical block is controllable with its nonzero
input component. The cart poles at zero differ from the angular poles.
With common normalized damping, the angular polynomial roots can be shared
only if $\epsilon_1\rho_1=\epsilon_2\rho_2$. At such a shared pole a linear
combination of the left eigenvectors annihilates the single input. With
equal-sign rods and matching $\rho_i$ the difference mode obeys its own
unforced second-order equation. For double upright it has a positive pole
and the equilibrium is not stabilizable. For double hanging its poles
are stable, and a mixed up/down equilibrium has distinct spectra even
with equal lengths. If damping rates are varied independently, the
general PBH condition is intersection of the two angular pole sets.

The matching condition depends on **effective length** $J_i/c_i=2k_iL_i$.
It includes unequal geometric lengths with reciprocal inertia-factor
ratios. Changing a mass while preserving the mass profile does not change
the degeneracy curve. The cart force scale and condition number can still
change. In the nonlinear equations, equal effective lengths and damping
make the subspace $\theta_1=\theta_2$, $\dot\theta_1=\dot\theta_2$ invariant
under arbitrary shared cart motion. This gives an exact symmetry
constraint as well as the local unstable difference mode.

The figure reports the singular-value condition number of the force-input
controllability matrix after scaling distance by $L_1$, time by
$\sqrt{L_1/g}$ and force by supported weight. Near uniform equal lengths the
condition number grows from about 110 at ratio 1.10 to about 1,030 at 1.01
and 10,269 at 1.001. It is about 39.5 at the nominal pair.

![Length and inertia ratio condition map](conditioning.svg)

## Constrained coordination and recovery

Hermite–Simpson collocation fits the full forced nonlinear equations with
exact rest-to-rest endpoints. The optimizer integrates smoothed absolute
mechanical power and adds force slew and magnitude regularization.
It samples travel, velocity and power at knots and midpoints. Each policy
uses the same mechanical and actuator model.

The synchronized policy penalizes $1-\cos(\theta_1-\theta_2)$.
The sequential policy first reaches a tiny upright sector with low
short-rod speed while the long rod remains close to hanging at the
intermediate knot. It keeps the short rod in a broader upright sector
through the second capture. The joint policy chooses both phases
freely. The planner can use any of the four equilibrium angle pairs
as an endpoint. The saved mixed-equilibrium trajectories include
short-up/long-down to double upright and double upright to
short-down/long-up.

Time-varying discrete Riccati feedback uses chart linearizations of the
nonlinear force dynamics and exact frozen discrete transitions. The
terminal Riccati gain holds the specified equilibrium. The nonlinear
verification integrator tracks the resulting command under instantaneous
force and power saturation, with a small-angle sinusoidal attitude
error and independent energy accounting. The kick experiment adds
+0.39 rad/s to the short rod and −0.316 rad/s to the long rod.

## Results

| Policy, common 2.80 s deadline | Absolute swing work (J) | Peak force (N) | Peak cart excursion (m) | RMS angle separation |
| --- | ---: | ---: | ---: | ---: |
| Synchronized | 9.649 | 21.39 | 0.820 | 14.6° |
| Sequential | 13.087 | 19.96 | 0.420 | 90.0° |
| Joint | 5.122 | 13.28 | 0.651 | 37.5° |

Joint optimization reduces absolute work by 46.9% compared with the
synchronized candidate and 60.9% compared with the sequential candidate.
Sequential capture needs the least rail excursion. The candidates are
numerically verified local solutions. The nominal joint trajectory
recovers from its asymmetric mid-swing kick with final angle error
below 0.03° and force under 13.4 N.

Length ratios as close as 1.005 admit a nominal computed joint swing-up.
This performance from exact symmetric hanging rest differs from
disturbance rejection. The same asymmetric 0.20 rad/s kick recovers
at length ratios 1.20 and 1.08. At 1.02 and 1.005 the tested feedback
saturates and violates the speed and workspace budgets.

A small common acceleration sinusoid centered near the hanging
frequencies, 0.931 Hz and 0.696 Hz, preferentially injects energy into
one rod. The nine-cycle short-frequency experiment leaves average
relative excitation of 0.0718 J in the short rod and 0.000776 J in the
long rod. The long-frequency run yields 0.000876 J and 0.0882 J.
These are small-excitation experiments with the full nonlinear cart
dynamics. Large-angle swing-up uses the optimized phase and flux
history. [Results](results.json) record actuator, energy, phase,
condition number and disturbance data.

## Run the lab

[Open the interactive replay](web/index.html) to compare phase histories,
modal exchange, mixed equilibria and resonance. Start the local solver
to change the length ratio, mass ratio, inertia factor or perturbation
and reoptimize the shared drive.

```sh
python -m pip install -r requirements.txt
OPENBLAS_NUM_THREADS=1 python server.py
```

Open [the live lab](http://127.0.0.1:8768/web/).

```sh
OPENBLAS_NUM_THREADS=1 python -m unittest discover -s tests -v
OPENBLAS_NUM_THREADS=1 python tools/make_artifacts.py
```

Tested with NumPy 2.3.5, SciPy 1.17.0 and CasADi 3.8.2. The validation
compares analytic and AD force linearizations, checks both energy
identities against finite differences, tests the predicted degeneracy
away from equal geometric lengths and compares independent DOP853
and RK45 nonlinear replays.
