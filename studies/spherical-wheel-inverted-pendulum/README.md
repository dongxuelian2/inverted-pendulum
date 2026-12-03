# Spherical-wheel inverted pendulum on curved terrain

![Computed sphere rotation and curved-surface tracking](animation.svg)

A rolling sphere supports a rigid balancing body. Three motorized
omniwheels fixed inside the body produce calibrated spin-axis torques
on the sphere and equal opposite torques on the body.
The contact calculation resolves both rolling constraints and bounded
traction on a smooth curved height field.

[Open the interactive lab](web/index.html) · [Contact and tracking measurements](results.json)

## Contact geometry and rigid-body equations

Let \(r_s(\xi)=(\xi_1,\xi_2,h(\xi))\), with upward unit normal \(n\).
In a regular normal offset chart the sphere center is
\(c=r_s+Rn\) and \(J=D_\xi c=D_\xi r_s+R D_\xi n\).
The code evaluates the gradient and Hessian of the analytic terrain.
\(\xi\) is the surface parameter at contact. The upper center of
mass is \(c+\ell A e_z\) for body rotation \(A\in SO(3)\).
The generalized speed is \(v=(\dot\xi,\omega_s,\omega_b)\),
with world angular velocities. Sphere and body use separate unit
quaternions. Let \(E_t\) contain an orthonormal tangent frame and
\(l=\ell A e_z\). The two-component slip velocity is

$$
s=Cv,\quad C=E_t^T[J\quad R[n]_\times\quad 0],\qquad
v_b=[J\quad0\quad-[l]_\times]v.
$$

The sign in \(C\) follows from the contact velocity
\(\dot c+\omega_s\times(-Rn)\). D'Alembert's principle gives
\(M\dot v=f+B u+C^T\lambda\). The mass matrix is the positive
diagonal rotational inertia plus the two translational pullbacks by
\(J\) and the upper-body Jacobian. Bias terms include
\(\dot J\dot\xi\), \(\omega_b\times(\omega_b\times l)\), gravity and
viscous losses. Identical principle with unit quaternions enforces the
body and sphere rotations along the integrated angular velocities.

The nominal rolling acceleration solves \(C\dot v=-\dot C v\)
through the two-by-two Schur complement. For rolling on ordinary
terrain, the exact reaction is recovered while \(\|\lambda\|\le\mu N\).
\(N\) is reconstructed from the projection of the combined
translational Newton balance onto \(n\). The friction projection uses
the fact that \(N\) is affine in the tangential reaction after momentum
elimination. A regularization of tangential traction permits slip
when the cone is active. Positive normal force is a guard of this
supported-contact model.

Motor axes are the three body directions separated by \(120^\circ\)
around the vertical with a nonzero vertical component. In world
coordinates the motor matrix stacks zero translation rows, \(A D_m\)
and \(-A D_m\). This respects the internal angular-momentum exchange.
Drive power is \((A D_m u)^T(\omega_s-\omega_b)\).
The balance of total energy includes this power, viscous losses and
\(\lambda^Ts\). An independent KKT solve and a continuous compliant
traction law verify constraint and tracking behavior.

## Terrain-aware balance and path tracking

Static equilibrium requires
\(\tau_{\rm ff}=-(M_s+M_b)R\,n\times g\) from the sphere's contact
moment, and \(M_b l\times g=\tau_{\rm ff}\) from the upper body.
This yields an uphill horizontal component of the upper-body axis,
\(l_h/\ell=-(M_s+M_b)R\, n_h/(M_b\ell)\).
The flat-ground LQR linearizes the actual rolling model and the
terrain-aware controller adds this equilibrium slope, its time
derivative and acceleration feed-forward. Curvature contributes
explicitly to the normal-offset Jacobian and the no-slip acceleration
bias. The tangent linearization couples lean and horizontal acceleration
through the same internal axes. Low friction constrains feasible
lean acceleration even where the linearized control pair is full rank.

A smooth two-axis path and a narrow curved reference test directional
tracking, slope transfer and finite starting lean. A joint finite
search over path shape and duration measures the tracking/work tradeoff
within common endpoints.
The ordinary controller on the same curved terrain serves as a matched
baseline. A local low-friction patch and an external impulse exercise
the contact force limit. The direct passage and the planned detour share
the same contact model and endpoints. The trajectory trials preserve the
world sphere quaternion, used by the browser to draw the rotating
sphere's three great circles.

## Run the lab

From this study directory on Linux with Python 3.11 or newer:

~~~sh
python -m pip install -r requirements.txt
OPENBLAS_NUM_THREADS=1 python tools/make_artifacts.py
OPENBLAS_NUM_THREADS=1 python -m unittest discover -s tests -v
OPENBLAS_NUM_THREADS=1 python server.py --port 8000
~~~

The scene shows the sphere, contact force, body lean, tracking trail,
and measured surface mesh. The experiments cover the regular terrain
chart in sustained contact.
