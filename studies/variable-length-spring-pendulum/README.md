# Variable-Length Spring Pendulum

A point-mass cart-pole with a telescoping tip, an equal counter-slider, and a coaxial spring and damper. Fixed, passive, and motorized configurations start in the same hanging equilibrium and end in the same upright equilibrium. Open [the interactive replay](web/index.html) to inspect the mechanism, actuator forces and energy exchange.

## Model

Take $x$ as cart position, $\theta$ as angle clockwise from the upright vertical, and $s$ as extension from the spring's free length. The visible tip is at radius $b+s$. An ideal linkage moves an equal counter-slider at signed radius $-s$ on a parallel guide, with both positions projected onto the same axis in the diagram. The pivots and prismatic linkage are ideal, the guides and rod are massless, and the cart remains on a horizontal rail. The tip can change height while the total first moment about the pivot stays constant. For a single tip with an ordinary free spring, the stationary hanging and upright radii would differ by $2mg/k$. The linked slider makes the endpoints identical across all three modes with zero radial actuator force and an unstrained spring at both endpoints.

Let $M$ be cart mass and $m$ each slider's mass. A point at signed radius $\rho$ has coordinates $(x+\rho\sin\theta,\ \rho\cos\theta)$ and squared speed

$$
v^2+\dot\rho^2+\rho^2\omega^2
 +2v(\dot\rho\sin\theta+\rho\omega\cos\theta),
\qquad v=\dot x,\quad \omega=\dot\theta.
$$

Summing with $\rho=b+s,-s$ cancels the terms in $v\dot s$ and in the radial part of the gravitational force. Write $a=M+2m$, $h=mb$, and $J(s)=m[(b+s)^2+s^2]$, with $J'(s)=2m(b+2s)$. The kinetic energy $T$, gravitational potential $V_g$ measured from hanging rest, and spring potential $V_s$ are

$$
T=\tfrac12 av^2+h v\omega\cos\theta+\tfrac12J(s)\omega^2+m\dot s^2,
\qquad V_g=hg(1+\cos\theta),\qquad V_s=\tfrac12ks^2.
$$

The motor forces $F,U$ act in $x,s$, with positive $U$ extending the tip. In Lagrange's equations for $L=T-V_g-V_s$, the generalized forces are $F-d_xv,-d_\theta\omega,U-d_s\dot s$. The three generalized momenta are $av+h\cos\theta\,\omega$, $h\cos\theta\,v+J\omega$, and $2m\dot s$. Their time derivatives yield

$$
\begin{aligned}
a\ddot x+h\cos\theta\,\ddot\theta
 &= F-d_xv+h\sin\theta\,\omega^2,\\
h\cos\theta\,\ddot x+J(s)\ddot\theta
 &= hg\sin\theta-d_\theta\omega-J'(s)\dot s\,\omega,\\
2m\ddot s
 &= U-k s-d_s\dot s+\tfrac12J'(s)\omega^2.
\end{aligned}
$$

The cart-angle solve is nonsingular because $J\ge mb^2/2$ and
$aJ-h^2\cos^2\theta\ge Mmb^2/2>0$. In the fixed mode impose $s=\dot s=0$ before solving the first two equations. The lock supplies the radial reaction at zero radial speed. In the passive mode $U=0$ and all three equations evolve. In the active mode both motors are available. At the two common endpoints $(x,\theta,s,v,\omega,\dot s)=(0,\pi,0,0,0,0)$ and $(0,0,0,0,0,0)$, the force-free equilibria have the same stored spring energy and differ in gravitational energy by $2hg=1.962\ \mathrm{J}$.

### Energy and the radial coupling

Multiplying the equations by $v,\omega,\dot s$ and adding gives the mechanical energy balance

$$
\frac{d}{dt}(T+V_g+V_s)=Fv+U\dot s-d_xv^2-d_\theta\omega^2-d_s\dot s^2.
$$

For the radial storage $E_r=m\dot s^2+V_s$,

$$
\dot E_r=U\dot s-d_s\dot s^2+\underbrace{\tfrac12J'(s)\omega^2\dot s}_{P_{\theta\to r}},
\qquad
\dot V_s=ks\dot s .
$$

Over the permitted stroke $J'(s)>0$. Extending during rotation transfers energy into the radial subsystem, which can store it in the spring. Retraction transfers energy back. The angular equation also contains the corresponding change of angular momentum $J'(s)\dot s\,\omega$, which opposes swing while extending and assists it while retracting. The individual transfer $P_{\theta\to r}$ refers to the angular and radial energy partition above and is independent of motor work.

A disturbance is an ideal external cart impulse $I$. Positions and radial velocity stay continuous, and the jump in $(v,\omega)$ comes from solving the cart-angle inertia block with right-hand side $(I,0)$. The resulting kinetic-energy jump is recorded as external work.

### Parameters and limits

| Parameter | Value | Limit (both signs) | Value |
| --- | ---: | --- | ---: |
| Cart mass $M$ | 1.00 kg | Cart displacement | 0.88 m |
| Slider mass $m$, each | 0.20 kg | Cart speed | 3.30 m/s |
| Nominal tip radius $b$ | 0.50 m | Slider displacement | 0.16 m |
| Gravity $g$ | 9.81 m/s² | Slider speed | 1.15 m/s |
| Stiffness $k$ | 45 N/m | Cart motor force | 18 N |
| Cart drag $d_x$ | 0.10 N·s/m | Radial motor force | 7.5 N |
| Pivot drag $d_\theta$ | 0.012 N·m·s/rad | Cart motor power | 31 W |
| Radial drag $d_s$ | 0.30 N·s/m | Radial motor power | 4 W |

Spring, linkage and motor inertia are represented only by the two slider masses. Commands are force requests held between updates, with instantaneous symmetric force and power saturation at the plant. All modes share the same cart force and power limits; the active mode additionally has a radial actuator with its own force and power budget. The work comparison includes both actuators, but the modes are not constrained to the same aggregate instantaneous power. The stroke and speed bounds are trajectory constraints. The reported closed-loop trajectories remain inside them without artificial clamping or impact resets.

## Controller and experiment design

**Swing-up.** Direct multiple shooting optimizes 128 constant force intervals with two RK4 half-steps per interval. The dynamics and common endpoint equalities are imposed on this discretization. Position and speed are constrained at the nodes and half-nodes to 96% of the plant limits. The motor budget is tightened to 92%, with power constrained on both sides of each command change and at the half-node. The fast optimization minimizes duration plus small mechanical-work and force-increment penalties. At the common 2.50 s deadline the objective is smooth absolute mechanical work plus a small squared force-increment penalty. The optimization integrates $\sqrt{P^2+0.03^2}$ per motor using Simpson quadrature. Deterministic starting paths and cross-mode warm starts are tried, and the lowest feasible objective found supplies each reference.

**Tracking and stabilization.** The first optimized cart command breaks the hanging symmetry, and a time-varying discrete LQR corrects full-state deviations through swing-up. Each gain is computed by linearizing the nonlinear step map and solving the finite-horizon Riccati recursion backwards from the upright solution. At the terminal time the controller switches to upright state feedback at 50 Hz. With passive elasticity the unactuated radial block at upright is a stable damped oscillator. The active controller interpolates feedback gains at 13 radii. For a smooth target $s_d$, its exact feedforward on the upright trajectory is $U_d=2m\ddot s_d+d_s\dot s_d+ks_d$. Piecewise quintics connect all height targets with zero speed and acceleration at their ends.

**Work.** The principal comparison is $W_{\mathrm{abs}}=\int (|Fv|+|U\dot s|)\,dt$, using the actual applied forces up to the common terminal condition. This metric counts driving and braking effort at each actuator before adding them. The table also gives positive mechanical work $W_+=\int [\max(Fv,0)+\max(U\dot s,0)]\,dt$, the ideal mechanical draw with dissipative braking. Electrical conversion, holding current and regeneration are outside the model. The comparison ends before the post-swing hold and height tests.

## Results

### Same hanging and upright endpoints

The time column measures each solved reference horizon and the endpoint is checked in the nonlinear closed-loop replay. As a second swing-up measure, capture is the first entry within 25 mm of the center, 2° of the upright and 8 mm of the nominal length, with speeds below 0.08 m/s, 0.18 rad/s and 0.065 m/s respectively, maintained for 0.30 s.

| Objective | Mode | Time (s) | Capture (s) | Peak cart force (N) | Peak radial force (N) | Cart work (J) | Radial work (J) | Total abs. work (J) | Positive work (J) |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Fast | Fixed | 1.284 | 1.279 | 16.56 | 0.00 | 21.317 | 0.000 | 21.317 | 11.938 |
| Fast | Passive | 2.000 | 1.996 | 16.56 | 0.00 | 28.942 | 0.000 | 28.942 | 15.832 |
| Fast | Active | 1.050 | 1.047 | 16.56 | 6.90 | 14.434 | 2.338 | 16.771 | 9.688 |
| Low work | Fixed | 2.500 | 2.484 | 16.56 | 0.00 | 4.495 | 0.000 | 4.495 | 3.497 |
| Low work | Passive | 2.500 | 2.496 | 16.56 | 0.00 | 7.082 | 0.000 | 7.082 | 4.867 |
| Low work | Active | 2.500 | 2.490 | 16.56 | 6.78 | 1.920 | 1.107 | 3.027 | 2.815 |

Active telescoping shortens the fast swing by 18.2% relative to the fixed rod. With equal time, it cuts total absolute work by 32.6% relative to fixed and by 57.3% relative to passive. All solutions reach the same tightened cart-force ceiling. The passive spring exchanges energy with the rotation but requires a longer, more expensive swing here to arrive at full radial rest.

The active low-work trajectory reaches 0.531 J of spring storage and releases 1.119 J cumulatively across multiple compression and extension phases. Its signed angular-to-radial transfer is −0.841 J, so overall the radial subsystem feeds rotation. To isolate the spring, a separate optimization with the same active mechanism, limits and inertia but $k=0$ reaches upright in 0.961 s in the fast case and uses 3.019 J in the equal-time case. The spring increases the fast time, and the equal-time work difference of 0.008 J is smaller than the observed mesh sensitivity. Active modulation of the inertia accounts for the measured swing-up advantage over the fixed rod.

The spring does provide unpowered recentering. In a release from 0.60 m at upright on the invariant vertical trajectory, removal of radial force returns the spring-loaded tip to within 5 mm of the nominal radius and 0.03 m/s within 9.368 s, with a peak radial speed of 1.005 m/s. With the spring bypassed, the tip stays at 0.60 m. The angle is initialized exactly upright for this radial recovery test.

### Height and impulse tests

- A +0.22 N·s cart impulse at the nearest command boundary to 42% of each fast reference is rejected in every mode. All six state components finish within 0.0034 of their targets in their respective SI units after the additional 1.40 s hold. The same feedforward inputs followed by upright feedback yield no capture within the test window when swing-phase feedback is removed.
- With an upright +0.34 N·s cart impulse 1.18 s into the hold, both cart-only modes recover while maintaining their nominal height. The active controller tracks the 0.50 → 0.62 → 0.39 → 0.50 m height profile. It reaches both extrema within 0.4 mm, stays within 1.05° of the vertical during the height run, and spends another 0.061 J at the cart and 1.127 J at the radial drive.
- Dense RK4 replay checks displacement, speed, force and power across all closed-loop runs. Independent DOP853 replay checks the optimized fast endpoints, and the tests repeat work integration at half the step. Maximum energy-balance residual is 3.6 × 10⁻⁶ J over the closed-loop examples, including kinetic-energy jumps. Local closed-loop spectral radii are below one at every tested upright length.
- At 96 and 128 shooting intervals, the fast times shift by at most 0.006 s, the equal-time work totals change by at most 0.062 J, and the ordering of all three modes holds. These values concern locally optimized solutions and finite numerical verification. The limit checks apply to these tested trajectories and impulse cases.

## Run on Linux

Python 3.12, NumPy 2.3.5 and SciPy 1.17.0 were used. Run from this study directory.

~~~sh
python -m venv .venv
. .venv/bin/activate
python -m pip install -r requirements.txt
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
python -m unittest discover -s tests -v
python experiment.py
python tools/make_artifacts.py
~~~

Open [web/index.html](web/index.html) directly from the checkout. The lab runs offline, with synchronized playback, a scrubber, mode and scenario selection, spring state readouts, and an energy plot. [animation.svg](animation.svg) is a script-free loop from the same simulated fast trajectories.

Recompute the deterministic references with CasADi 3.8.2 and its bundled IPOPT. The checked-in commands let the tests, browser, and figures run without the optimizer.

~~~sh
python -m pip install -r requirements-optimize.txt
python tools/optimize.py
python tools/make_artifacts.py
~~~

To reproduce the mesh comparison, add the following commands after installing the optimizer.

~~~sh
python tools/optimize.py --intervals 96 --output /tmp/spring-pendulum-96.json
python experiment.py --references /tmp/spring-pendulum-96.json
~~~
