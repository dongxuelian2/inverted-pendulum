# Large-scale networked inverted pendulum array

![Computed 50-rod ring response](animation.svg)

Planar pendula share passive mechanical coupling and have individual
fixed supports. A subset of the pivots receives torque. This study
compares nonlinear capture, collective swing-up, traveling launches,
communication lag and combined motor/link failures across chains,
rings, grids and reproducibly generated irregular graphs.

[Open the interactive lab](web/index.html) · [Modal and experiment measurements](results.json)

## Mechanical model

Let \(\theta_i=0\) be upright, \(\theta_i=\pi\) hanging, and
\(a_i=(\sin\theta_i,\cos\theta_i)\) be the tip's displacement
relative to its pivot. Ideal two-axis elastic couplings apply to
relative tip displacement in translating guides. For each graph edge,
the potential is \(k|a_i-a_j|^2/2=k(1-\cos(\theta_i-\theta_j))\).
Different pivots have the same displacement origin in the linkage.

$$
I_i\ddot\theta_i=g_0\sin\theta_i - c\dot\theta_i
       -k\sum_{j\sim i}\sin(\theta_i-\theta_j)+(B u)_i,\qquad
E=\tfrac12\sum I_i\dot\theta_i^2+g_0\sum\cos\theta_i
       +k\sum_{ij\in E}(1-\cos(\theta_i-\theta_j)).
$$

The unit mass moment makes \(g_0=9.81\) N·m and the nominal moment
of inertia is \(1\) kg·m². The coupling constant is 17 N·m and the
viscous coefficient is 0.13 N·m·s/rad. Each motor has a 32 N·m
cap. Work sums all active motor \(|u_i\dot\theta_i|\) integrals.
A physical link failure removes its stored energy from the model
and is included in the energy ledger. The simultaneous local impulse
has an independently calculated energy jump.

## Exact spectral and actuator tests

At upright, identical inertias give graph-mode polynomials
\(I s^2+cs+k\lambda-g_0\) for every Laplacian eigenvalue \(\lambda\).
Modes with \(k\lambda<g_0\) are unstable. At equality one eigenvalue
is zero. If \(V_\lambda\) spans the graph eigenspace, PBH requires
\(\operatorname{rank}(B^TV_\lambda)=\dim V_\lambda\) for every unstable
or marginal \(\lambda\). This follows by decomposing the second-order
linear pair in the orthogonal graph basis. The coupled velocity part
of a left eigenvector is nonzero for the relevant root. That converts
the first-order PBH condition to the observed eigenspace rank check.

On a ring each nonzero wavenumber below Nyquist has a two-dimensional
sine–cosine eigenspace. One motor cannot control both. With two motors
\(d\) sites apart, the determinant on wavenumber \(j\) is proportional
to \(\sin(2\pi jd/n)\), giving an exact layout obstruction.
An adjacent pair satisfies the rank test for every nonzero
non-Nyquist wavenumber, although conditioning can be poor. In the
symmetric one-motor case a blocked unstable mode is excited explicitly.

For collocated proportional control \(u=-K_pB^T\theta\), a stabilizing
\(K_p\) exists precisely when \(kL_{\mathcal P\mathcal P}-g_0I\)
is positive definite on the unactuated principal block. Necessity
uses restriction to zero angles on motors. Sufficiency follows from
the Schur complement after increasing \(K_p\) on motor nodes.
Positive damping then makes the second-order energy Lyapunov function
strict in the LaSalle sense. This result assumes zero communication
delay and uses the linearized dynamics.

## Implementation and experiments

Central LQR uses the full coupled linearization. The modal controller
retains unstable and weakly stable modes. With identical inertias,
retained modes feed omitted stable modes through the actuators,
while the omitted modes have zero linear feedback into retained
modes. The resulting closed loop is block triangular. This proves
the reduced controller's local nominal stability if the retained
closed loop is Hurwitz. Peak torque saturation and finite-amplitude
terms are evaluated separately in nonlinear simulation.

Local control uses one delayed position and velocity pair per motor.
The traveling swing-up applies staggered phase references to
graph-nearest motor clusters. At capture it switches into balance.
Parameter dispersion, cut links, motor outages, and a 55 ms sensor
delay are represented in the relevant cases. The archive reports
actuator count, graph-mode conditioning, grounded stiffness margin,
energy, numerical defects and feedback coordinate count up to
150 rods. Riccati solve time is host-dependent. The two independent
integrators use explicit held-input dynamics over sampled intervals.

## Run the lab

From this study directory on Linux with Python 3.11 or newer:

~~~sh
python -m pip install -r requirements.txt
OPENBLAS_NUM_THREADS=1 python tools/make_artifacts.py
OPENBLAS_NUM_THREADS=1 python -m unittest discover -s tests -v
OPENBLAS_NUM_THREADS=1 python server.py --port 8000
~~~

Highlighted pivots have actuation. The graph scene shows localized
impulse propagation and the loss of synchronization for blocked layouts.
