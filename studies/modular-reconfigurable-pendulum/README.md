# Self-reconfigurable modular inverted pendulum

![Computed five-module transfer to a second socket](animation.svg)

Five rigid links share two powered carriages. The first carriage moves on a
horizontal floor rail. The second carries a powered telescopic lift with a
guided collar and a powered basal pivot. After the latch opens, each subchain
continues to receive force and torque from its own carriage. Every interior
joint remains passive with a torsion spring and a dashpot. The lift remains
available during release, docking and locked operation.

[Open the interactive lab](web/index.html) · [Experiment measurements](results.json)

## Kinematics and continuous dynamics

Position is measured in metres, angle clockwise from vertical in radians.
Let \(q=(x_A,x_B,z_B,\theta_1,\ldots,\theta_5)\). Select an interface
\(s\in\{1,2\}\), so chain A contains links \(1,\ldots,s\).
For each chain and for each link in that chain,

$$
e(\theta)=(\sin\theta,\cos\theta),\quad
r_i=r_{\rm base}+\sum_{j<i}\ell_j e(\theta_j)
                       +\tfrac12\ell_i e(\theta_i),\quad J_i=D_qr_i .
$$

The sum begins at the first link of the same chain. The center acceleration
is \(J_i\ddot q+b_i\), where each preceding link contributes
\(-\ell_j e(\theta_j)\dot\theta_j^2\) to \(b_i\) and link \(i\) contributes
half its own. D'Alembert's principle with carriage masses and central
moments \(m_i\ell_i^2/12\) gives

$$
M=M_{\rm carriage+spin}+\sum_i m_iJ_i^TJ_i,\qquad
M\ddot q=B u+\sum_i m_iJ_i^T(g-b_i)-\nabla V_{\rm hinge}
              +f_{\rm lift\ weight}-D\dot q+C^T\lambda .
$$

\(B\) selects the two horizontal drives, the lift and the two basal pivots.
Their bounds are 32 N, 28 N, 45 N, 6 N·m and 5 N·m. Each interlink hinge
has stiffness 23 N·m/rad and damping 0.30 N·m·s/rad. Each generalized
coordinate has an additional viscous coefficient 0.11 in its corresponding
SI unit. All five link masses and lengths are specified in
[model.py](model.py).

In serial mode the socket is at the outer tip of chain A. In parallel
mode it is on the outrigger at \((x_A+0.60,0.12)\). A floating collar aligns
before the pin engages. Its measured offset \(d\) becomes fixed in the
socket material frame on engagement. With \(p(q)\) the socket position
and \(R(\theta_s)\) its material frame, the closed constraints are

$$
g_\ell=(x_B,z_B)-p(q)-R(\theta_s)d=0,\quad
C=Dg_\ell,\quad C\ddot q=-\dot C\dot q .
$$

The parallel socket has constant attitude. Closure enforces two position
constraints and retains relative revolute motion at the pin. The
acceleration solve uses \(CM^{-1}C^T\), with explicit constraint-drift
feedback in the time integrator. For exact compatible states this
feedback is zero. Constraint power is \(\lambda^TC\dot q=0\).

## Capture, release and controllability

The latch is armed only after the planned travel interval. The simulation
locates the first entry into the capture window of 8 mm separation,
0.11 m/s relative translational speed, 0.11 rad axis misalignment and
0.53 rad/s relative angular speed. Allowed impulse is at most 0.28 N·s.
The code models release under 24 N and records whether the closed load
remains under the 52 N collar rating.

At capture the rod and carriage positions are continuous. A plastic
latch adjusts generalized velocities by the equal and opposite port
impulses

$$
\Lambda=-(CM^{-1}C^T)^{-1}C\dot q^-,\qquad
\dot q^+=\dot q^-+M^{-1}C^T\Lambda .
$$

The change in generalized momentum is \(C^T\Lambda\). The net external
linear momentum can change through guide and pivot reactions. For every
admissible velocity \(w\) the impulse does zero virtual work,
\(w^TM(\dot q^+-\dot q^-)=0\). The kinetic-energy loss is precisely
\(\tfrac12(C\dot q^-)^T(CM^{-1}C^T)^{-1}(C\dot q^-)\), which follows from
\(M\)-orthogonality of the post-impact velocity and the correction.
A load-admissible release carries position and velocity through unchanged.

Projection onto a basis \(Z\) of the tangent space produces local
inertia \(Z^TMZ\) and the corresponding projected linear control pair.
The numerical PBH calculation tests each eigenvalue with nonnegative
real part. Its finite-difference sensitivity and the rank drop in the
locked mechanism are reported separately from the continuous motion
experiments. This supplies a local, configuration-specific test.

## Control and measurements

Each carriage and pivot uses measured-state bounded feedback.
The path family commands an out-and-back excursion with a smooth
velocity profile, and the pin closure time is determined from the
physical guard. A discrete socket enumeration with a bounded scalar
search over transport time minimizes integrated absolute work plus
2.5 J/s of capture delay. The scalar result is a local, restricted-family
optimization.

Serial re-docking and the matched locked run use identical motor limits,
travel request and support geometry. The locked mechanism can reject a
transport request at the cost of opposing actuator work. Parallel
capture, one-module isolation, and a missed deadline exercise different
guards. The recorded trajectories use the nominal search seeds so that
the same paths can be reproduced for the matched test. Work includes
all five drives. The energy audit includes viscous loss, latch heat
and an optional external pitch impulse. An independent DOP853 run checks
the redocking time and work. A finite-stiffness collar alternative replaces
the exact closure forces with physical deformation and damping, and
compares capture timing and load. The assembly is planar on mechanical guides
and is shown from a freely rotatable spatial camera.

## Run the lab

From this study directory on Linux with Python 3.11 or newer:

~~~sh
python -m pip install -r requirements.txt
OPENBLAS_NUM_THREADS=1 python tools/make_artifacts.py
OPENBLAS_NUM_THREADS=1 python -m unittest discover -s tests -v
OPENBLAS_NUM_THREADS=1 python server.py --port 8000
~~~

Open the URL printed by the server for parameter changes and disturbance
reruns. The HTML page also replays the archived integrations directly.
