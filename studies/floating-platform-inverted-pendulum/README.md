# Wave-driven floating-platform inverted pendulum

![Computed hull motion, wave surface and pendulum](animation.svg)

A free six-degree-of-freedom hull carries a two-axis driven pendulum.
Four horizontal and four vertical thrusters act at fixed hull-mounted
locations. Hull pose and wave load are integrated with the pendulum's
reciprocal inertial and gravitational effects.

[Open the interactive lab](web/index.html) · [Wave and energy measurements](results.json)

## Hull and pendulum

Use \(q=(p,\phi,\theta,\psi,\alpha,\beta)\), where \(p\in\mathbb R^3\),
the hull attitude is \(R=R_z(\psi)R_y(\theta)R_x(\phi)\), and
\((\alpha,\beta)\) are angles relative to the hull. The bob position is
\(r=p+R(r_h+\ell n(\alpha,\beta))\) with
\(n=(\sin\alpha\cos\beta,\sin\beta,\cos\alpha\cos\beta)\).
Let \(J=\partial r/\partial q\), and \(W\) map hull Euler angle rates
to world angular velocity. The exact rigid-body and point-bob kinetic
energies give

$$
M=\operatorname{diag}(m_{\rm hull} I_3,0_5)+M_a
  +\operatorname{embed}(W^TRI_bR^TW)+m_bJ^TJ ,
$$

with constant generalized added inertia \(M_a\).
The gyroscopic bias in the angular equations is
\(W^T(RI_bR^T\dot W\dot q_{\rm ang}+\omega\times RI_bR^T\omega)\).
The reciprocal bob bias is \(m_bJ^T\dot J\dot q\).
The hydrostatic and mooring stiffnesses are diagonal in the hull
chart. Buoyant equilibrium offsets total weight and the remaining bob
potential is \(m_bg_0(r_z-p_z)\). The equations therefore follow from

$$
M\ddot q+\text{geometric bias}+\nabla V+D\dot q
   =B(q)u+\tau_{\rm wave}-\operatorname{embed}(f_{\rm r}) .
$$

The thrust-column for thruster \(i\) is
\((R d_i,W^T R(p_i\times d_i),0_2)\). The two pivot torque columns
act on relative coordinates, with the reaction on the hull encoded by
the reduced joint virtual work. Each thruster supplies at most 8.5 N
and each gimbal supplies at most 12 N·m.

The load model uses a superposition of directional deep-water
plane waves. For \(\eta_i=a_i\cos(\omega_it-k_i d_i^Tp+\varphi_i)\)
and \(k_i=\omega_i^2/g_0\), load components scale with wave height,
wave slope and horizontal orbital acceleration. Eight seeded wave
components form the irregular sea. The extreme case increases the
same amplitudes. Coefficients are explicit engineering surrogates for
a small hull. A separate memory model adds retarded radiation

$$
\dot f_{{\rm r},i}=-a_i f_{{\rm r},i}+b_i\dot q_i,\qquad i=1,\ldots,6 .
$$

Its storage \(f_{{\rm r},i}^2/(2b_i)\) gives an energy proof:
\(\dot E=u^TB^T\dot q+\tau_{\rm wave}^T\dot q-\dot q^TD\dot q
-\sum a_i f_{{\rm r},i}^2/b_i\). The radiative gains are positive and
the retarded force term is passive in this model. Individual mechanical
powers and the electrical proxy \(0.71\sum_{\rm thrust}|u_i|^{3/2}\)
plus gimbal absolute work at 79% efficiency are both integrated.

## Control and frequency response

The upright linearization provides a joint continuous-time LQR and a
pendulum-only LQR. The actuator allocation solves a minimum-norm
wrench problem and clips each propulsor independently. The forecast
policy uses a measured-wave load estimate and its 0.26 s prediction
from known component parameters. Hanging start uses a bounded
inverse-dynamics angle ramp while the hull remains in closed loop.

For the linear joint controller the directional response to a unit
pitch forcing is \(C(i\omega I-A_{\rm cl})^{-1}B_{\rm pitch}\).
The experiment samples hull pitch and world-relative pendulum pitch.
The latter has the sum of hull pitch and relative pitch at first
order, so its transfer zeros can differ from the hull's. The published
sweep is a finite numerical response curve; its values depend on
the stated surrogate hydrodynamics and feedback.

The matched experiment quantifies world lean, heave, roll, pitch and
energy proxies for all three policies. The verification uses retarded
radiation, independent time integration and a 48 s irregular sea.
The model treats moderate hull motion without resolving viscous vortex
shedding, impact with steep waves or device-scale propulsion efficiency.
The hydrostatic/added-mass split and memory term follow standard
marine craft and radiation formulations.
[Fossen, Marine Craft Model](https://www.fossen.biz/html/marineCraftModel.html) · [Cummins, 1962](https://dome.mit.edu/handle/1721.3/49049)

## Run the lab

From this study directory on Linux with Python 3.11 or newer:

~~~sh
python -m pip install -r requirements.txt
OPENBLAS_NUM_THREADS=1 python tools/make_artifacts.py
OPENBLAS_NUM_THREADS=1 python -m unittest discover -s tests -v
OPENBLAS_NUM_THREADS=1 python server.py --port 8000
~~~

The numerical lab shows directional wave elevation, hull movement,
upright balance and simultaneous energy and wave loading.
