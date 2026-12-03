# Multi-rod robotic juggling and dynamic balancing

![Computed three-rod throws, flips and captures](animation.svg)

One stationary platform uses three independently powered Cartesian
hands on a common 240 W mechanical-power bus. Each hand has three
linear motors and a rotary wrist in an individually inclined vertical
plane. It grasps the rod by one end, controls the release twist,
withdraws and moves to the predicted catch location. Each rod has
independent Cartesian inertia, attitude, and free-flight motion.

[Open the interactive lab](web/index.html) · [Capture and demand measurements](results.json)

## Flight and contact dynamics

For a rod of mass \(m=0.24\) kg, length \(\ell=0.50\) m and transverse
inertia \(I=m\ell^2/12\),

$$
\ddot p=g,\qquad \dot n=\omega\times n,\qquad
\omega(t)=\omega(0),\qquad
n(t)=\exp(t[\omega]_\times)n(0).
$$

The constant angular velocity is exact for the chosen symmetric rod
when its initial axial spin is zero. An applied external disturbance
changes linear velocity at its own event time. The gripper does no work
on a free rod. The flying hand remains independently actuated with known
Cartesian mass and wrist inertia.

At capture the end lever is \(r=-\ell n/2\). Let \(e_w\) be the
wrist axis and \(W=\operatorname{diag}(m I_3,I,m_hI_3,I_h)\) the
combined rod and hand inertia. The rigid grasp conditions for the
velocity \(v=(\dot p,\omega_w,\dot x_h,\dot\psi)\) are

$$
Jv=0,\qquad
J=\begin{bmatrix}
I_3&e_w\times r&-I_3&0\\
0&1&0&-1
\end{bmatrix}.
$$

The catch law locates the end in the actual position and attitude
window. It then applies \(\Lambda=-(JW^{-1}J^T)^{-1}Jv\) and
\(v^+=v+W^{-1}J^T\Lambda\) while retaining position and attitude.
The first three components of \(\Lambda\) exchange equal and opposite
linear momentum. The last component carries the angular weld impulse.
A closing gripper rejects excessive relative speed or impulse. The plastic
loss is \(-\Lambda^TJv^-/2\). The gripper uses a positive lock and its
closure rating is expressed as a measured wrench and geometry envelope.

In the closed grasp phase the hand follows a twice differentiable
position-servo trajectory. Inverse dynamics gives the force on the rod
\(F_g=m(\ddot p-g)\) and the wrist torque
\(\tau_g=I\dot\omega_w-e_w^T(r\times F_g)\). Motor load adds the gripper
body inertia and weight. The numerical work calculation includes the
unloaded hands in flight. Capsule centerline distance is solved over
two finite line segments by an interior least-squares candidate and all
four box-boundary candidates. The radii are then subtracted. When
capsules meet, their two contact inverse inertias add to an effective
three-dimensional contact mobility. The pair impulse is first solved for
normal restitution and tangent sticking. If that solution leaves the
friction cone, the solver uses an opposing slip impulse subject to the
same restitution equation and a non-increasing energy check. Equal
opposite impulses at the common point conserve total linear and angular
momentum in the absence of external impact loads. The nominal schedules
have positive sampled capsule clearance. Signed motor work is integrated
phase by phase to close the energy budget including impacts and the kick.

## Event coordination and stability

Each lane alternates throws to either side and makes one full rotation
per flight. The retained catch state initializes a braking, upright
dwell and launch trajectory. The hand initially follows the nominal
flight prediction. When the delayed measurement is received it infers
the flight state and computes a new intercept, preserving hand position,
speed and acceleration at the update. Infeasibility is reported when
the geometry, impulse, workspace or bus bound is exceeded. A missed catch
trial terminates at the first actual floor contact.

A schedule scan jointly varies flight duration and stagger between
hands on the same periodic cycle. The stagger reduces the maximum
simultaneous demand. The matched simultaneous launch is evaluated as an
inverse-dynamic feasibility test. It exceeds the bus rating and is
reported as an infeasible reference.

For the ideal servo and any regrasp state in an open neighborhood where
all event guards have positive slack, the matched relaunch position
and twist are constant after the closed grasp phase. This makes the local
return map on a release section constant, with derivative zero, for
fixed alternation parity. It is a finite-time reset result for the planned
phase and assumes the verified actuator envelope and exact servo tracking.
It is distinct from global stability or a hardware robustness guarantee.
An independent Cartesian/attitude ODE integration verifies ballistic
re-grasps numerically. The published power and clearance margins give
the scoped limits of the maneuver.

## Run the lab

From this study directory on Linux with Python 3.11 or newer:

~~~sh
python -m pip install -r requirements.txt
OPENBLAS_NUM_THREADS=1 python tools/make_artifacts.py
OPENBLAS_NUM_THREADS=1 python -m unittest discover -s tests -v
OPENBLAS_NUM_THREADS=1 python server.py --port 8000
~~~

The browser lab shows event chronology, actuator demand and rod trajectories.
Use the server to vary the disturbance and recompute the re-grasp.
