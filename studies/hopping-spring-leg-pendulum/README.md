# Hopping spring-leg inverted pendulum

![Computed repeated landings on multilevel terrain](animation.svg)

A planar hopper uses a spring-damper leg, an axial rebound actuator
and a torso reaction wheel. The foot sticks only during stance. Its
flight leg is an ideal low-mass steering linkage that chooses a reachable
landing location. The test course includes upward and downward transitions
and a 0.32 m platform.

[Open the interactive lab](web/index.html) · [Event and orbit measurements](results.json)

## Continuous and hybrid dynamics

Let \(q=(x,z,\theta)\), with \(\theta\) measured from upright.
For a hip offset \(a\) below the center of mass,
\(r_h=(x,z)-a(\sin\theta,\cos\theta)\).
During stance, \(p_f\) is fixed at the touchdown point,
\(\ell=\|r_h-p_f\|\), \(e=(r_h-p_f)/\ell\) and
\(J=e^TD_qr_h\). With compression \(c=(\ell_0-\ell)_+\),

$$
F=[kc-d\dot\ell+u_r]_+,\quad
D\ddot q=-mg_0e_z+J^TF-e_\theta u_w,\quad
\dot h=u_w,\qquad D=\operatorname{diag}(m,m,I).
$$

Here \(h\) is rotor angular momentum and \(u_w\) motor torque on that
rotor. Ascent and descent without contact both have \(F=0\). Rotor
power is \(u_w(h/I_w-\dot\theta)\), with the equal and opposite
body reaction. Angular momentum is conserved about the body center in
free flight. Axial power in extension is \(u_r\dot\ell\). The axial
drive has a 78 W cap, and the wheel torque and power have 5 N·m and
95 W caps.

Touchdown occurs when the planned toe reaches its selected terrace at
the neutral length. A short-entry pad law reduces inward radial velocity
by the fraction \(\alpha=0.075\). From momentum balance,

$$
P=-\frac{\alpha J\dot q^-}{JD^{-1}J^T},\qquad
\dot q^+=\dot q^-+D^{-1}J^TP .
$$

The position and wheel momentum remain continuous. The pad loses
\(\alpha(2-\alpha)(J\dot q^-)^2/(2JD^{-1}J^T)\).
Stance toe forces require \(|e_x/e_z|\le\mu=0.78\).
The liftoff guard is zero compressive force during extension.
Residual spring compression at that guard is dissipated in the
unloaded extension stop.

Total energy is \(mg_0 z+\dot q^TD\dot q/2+h^2/(2I_w)+kc^2/2\)
in stance and excludes spring energy in flight. The smooth loss is
\((kc+u_r-F)\dot\ell\), which can be audited separately from collision
and extension-stop heat. The experiment includes an optional finite
external impulse during flight or stance.

## Feedback and orbit stability

Apex feedback adjusts rebound force using the measured height error.
Foot placement combines a fore-aft speed term and a target-speed
correction. At liftoff the controller uses a ballistic prediction
to select a physically reachable terrace. The final toe guard uses
the chosen horizontal surface continuously, with bounded lateral
reach and edge margin. The nominal spring and damper are 308 N/m and
4.2 N·s/m. The study scans stiffness and damping and records successful
and failed crossings under common limits.

For the symmetric vertical case the apex map is invariant at
\(\theta=\dot x=\dot\theta=h=0\), which provides a one-dimensional
root problem for apex height. The independent translation symmetry
removes the neutral \(x\) coordinate from the full section. The code
differences the event-integrated map on
\((z,\theta,\dot x,\dot\theta,h)\) using two perturbation scales and
records all five Floquet multipliers. The map derivatives are local
finite differences of the actual hybrid trajectory. An independent
Runge–Kutta integrator checks corner-free landing times and course
distance. A separate hardening spring law adds a cubic force term
with the same small-compression stiffness and measures the change in
course travel. The terrain model resolves top-surface stance transitions
and checks toe reachability and contact friction.

## Run the lab

From this study directory on Linux with Python 3.11 or newer:

~~~sh
python -m pip install -r requirements.txt
OPENBLAS_NUM_THREADS=1 python tools/make_artifacts.py
OPENBLAS_NUM_THREADS=1 python -m unittest discover -s tests -v
OPENBLAS_NUM_THREADS=1 python server.py --port 8000
~~~

The scene shows spring compression, the supporting terrain and torso
pitch while the plot tracks energy, travel and phase.
