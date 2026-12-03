# Pendulum Lathe

Seven actively balanced towers carry a spindle, a tailstock, two independently fed tools, a loading cradle, an insert exchanger, and a steady rest. The spindle turns a flexible workpiece while the cutters move on their own inverted-pendulum links. A cycle raises the towers, loads and chucks the part, rough-turns it from both sides, exchanges an insert, finish-turns a taper and groove, and unloads the part. Elastic load transfer and finite motor torques determine its accuracy.

[Run the WebGL laboratory](#run-the-laboratory) · [Cycle results](results.json) · [Frequency study](frequency.json) · [Verification](#verification) · [Reproduction](#reproduction)

![Computed machining cycle with synchronized radius profile and process telemetry](animation.svg)

## 1. Mechanical layout

The machine has one inertial frame with axial coordinate $x$, lateral coordinate $y$, and vertical coordinate $z$. All mechanics use SI units. Ground bearings support seven spatial double pendulums. Each has a telescoping upper assembly. Axially compliant ties connect intermediate joints, forming loops around the stock and between the process and handling stations. Their springs allow the machine to lean, and the speed-controlled spindle and bearings sit on moving heads.

| Station | Motion | Interface |
| --- | --- | --- |
| Headstock | Two gimbals, lift stage and spindle rotor | Compliant collet and bounded slip torque |
| Tailstock | Two gimbals and lift stage | Axially floating center and passive rotor |
| Front and rear tool | Two independent gimbals, telescoping stage and wrist roll | Three-component turning force at the actual tool edge |
| Loader | Gimbals and lift stage with a two-point cradle | Finite-stiffness grasp at distinct cross-sections |
| Exchanger | Gimbals, lift stage and index drive | Compliant insert socket |
| Steady rest | Gimbals and lift stage with a roller | Unilateral normal reaction below the stock |

The nominal lower and upper lengths are 0.59 and 0.61 m. Slider travel is −0.42 to +0.31 m, with finite elastomer stops. Base and elbow drives are limited to 235 and 115 N·m per axis. Sliders are limited to 345 N. The spindle motor is limited to 9 N·m and 510 W. [Geometry](geometry.py) and [feedback](control.py) specify the per-channel limits, powers and reflected inertias. The 720 mm blank has nominal radius 73 mm, density 1180 kg/m³ and bending modulus 19 MPa. The material constants describe a compliant polymer surrogate.

The rigid-bed comparator fixes the lower gimbals of the spindle, tailstock, tools, and steady rest to a rigid reference bed. The loader and exchanger retain the same active handling mechanisms in both cases. It uses the same stock, process program, interface laws and actuator envelope on its dynamical upper stages. Locked coordinates have zero velocity and do no mechanical work. This comparison isolates the effect of a rigid foundation in the same cutter layout.

## 2. Multibody dynamics

For station $m$, let $q_m=(a,b,c,d,s,\phi)$ collect base and elbow angles, slider stroke and rotor roll. With $e_z$ the vertical unit vector,

$$
R_1=R_y(b)R_x(a),\quad R_2=R_1R_y(d)R_x(c),\quad R_3=R_2R_x(\phi),\qquad
p_e=p_0+l_1 R_1 e_z,\quad p_w=p_e+(l_2+s) R_2 e_z.
$$

The working point adds a local offset $R_3 d_m$. The loader offset uses $R_2$ because its cradle attaches to the stator. The angular Jacobian $G$ places each active joint axis in the world frame after its preceding rotations. For a point with offset $r$, positional Jacobian column $j$ receives $G_{\cdot j}\times r$, as well as the translation of its origin and $\partial_j s\, R_2e_z$ where applicable. A transported joint axis has derivative $\omega_{\rm parent}\times G_{\cdot j}$. The point acceleration at $\dot v=0$ includes $\dot\omega_\mathrm{conv}\times r+\omega\times(\omega\times r)$ and the slider term $2\dot s(\omega\times R_2e_z)$. Two massive members with distinct stroke ratios represent the telescoping assembly.

For component $i$ with world inertia $I_i$, mass $m_i$, Jacobians $J_i,G_i$ and velocity $\omega_i=G_i v$, the contributions are

$$
M_i=m_iJ_i^\top J_i+G_i^\top I_iG_i,\qquad
h_i=J_i^\top m_i(\dot J_i v+ge_z)+G_i^\top(I_i\dot G_i v+\omega_i\times I_i\omega_i).
$$

A spindle motor acts along the relative joint coordinate $\phi$. Angular inertia couples the accelerating rotor to its stator. Reflected joint inertias and the positive stock mass moment matrix give a symmetric positive-definite $M$ in the nonsingular chart. The coupled force balance is $M(q,S)\dot v+h(q,v,S)=Bu+Q(q,v,S,\chi)$, where $S$ holds stock moments and $\chi$ holds fixture engagement. Every external force enters through an appropriate Jacobian, and every internal force enters through a difference of Jacobians.

### Pin-jointed loops

For a tie between elbows $a,b$, let $\delta=p_b-p_a$, $d=\|\delta\|$ and $n=\delta/d$. In full coordinates $c=\ell-d(q)=0$ is the exact pin closure. The differential quantities are

$$
C=(-J_d,I),\qquad J_d=n^\top(J_b-J_a),\qquad
\dot J_d v=n^\top(\dot J_b-\dot J_a)v+\frac{\|(J_b-J_a)v\|^2-(J_dv)^2}{d}.
$$

The tie has midpoint inertia and effective axial inertia $m_t/4$. With $T$ formed by stacking $I$ over $J_d$, the reduced inertia is $T^\top M_{\rm full}T$ and the convective shift is $(0,\dot J_dv)$. The full saddle system satisfies $M_{\rm full}\dot v-C^\top\lambda=f$ and $C\dot v=-\dot C v$. Ideal pin reactions do zero reduced work because $CT=0$. Axial force remains finite and equals $k_t(d-d_0)+b_t\dot d$. A coherent base tilt moves all elbows by the same displacement, preserving tie lengths. Gravity retains negative potential curvature along this direction in upright free assemblies.

### Spinning flexible blank

Ten coordinates describe stock center $p_c$, rocking angles $(\alpha,\beta)$, spin $\theta$, and two bending modes per plane. Put $B=R_z(\alpha)R_y(\beta)$, $R=BR_x(\theta)$, and $f_n(x)=\sin(n\pi(x/L+1/2))$. For material coordinates $(x,y,z)$,

$$
p=p_c+xBe_x+\sum_{n=1}^2 f_n(x)B(w_{ny}e_y+w_{nz}e_z)+R(ye_y+ze_z).
$$

Define $p=\sum_i p_i(q)s_i$ for $s=(1,x,f_1,f_2,y,z)$ and $S_{ij}=\int s_i s_j\,dm$. Then

$$
M_w=\sum_{ij} S_{ij}J_i^\top J_j,\qquad
h_w=\sum_{ij} S_{ij}J_i^\top(\dot J_jv+\mathbf{1}_{j=0}ge_z)+\nabla U_b.
$$

The convective derivative transports the material-plane vectors while the rocking frame rotates. Their combined velocities produce the gyroscopic terms. Off-axis mass remains in $S$ when the cut is eccentric. Elastic energy is $\tfrac12\int E\bar I(x)\sum_{\eta\in\{y,z\}}[\sum_n w_{n\eta}f_n''(x)]^2dx$. The circumferential mean $\bar I$ gives an isotropic flexural stiffness while the full angle-resolved moments give rotary kinetic energy.

### Fixture reactions and impact

With gap component $d_i$, clearance $\epsilon$ and attachment fraction $\chi$, define $\bar d_i=\mathrm{sign}(d_i)(|d_i|-\epsilon)_+$. The centering law uses $F_i=-\chi[F_{\max}\tanh(k\bar d_i/F_{\max})+b\dot d_i]$. Its conservative part has potential

$$
U_i=\chi F_{\max}^2 k^{-1}\log\cosh(k\bar d_i/F_{\max}).
$$

The tailstock uses a softer axial scaling and the dual force scaling. Spindle and tail exchange equal axial torques $\tau=\chi\tau_{\max}\tanh((\omega_a-\omega_w)/\omega_0)$. The steady rest has a unilateral compliant normal. The stiffness ramps during engagement, and work from changing $\chi$ is included in the energy ledger.

For an instantaneous frictionless impact with active manifold Jacobian $J$, momentum and restitution give $M(v^+-v^-)=J^\top\Lambda$ and $Jv^+=-eJv^-$. Thus

$$
\Lambda=-(1+e)(JM^{-1}J^\top)^{-1}Jv^-,
\qquad \Delta T=\tfrac12(1-e)(Jv^-)^\top\Lambda.
$$

The implemented fixture transfers use compliant engagement with continuous $q,v$. The impact test checks the instantaneous limit separately. The external disturbance trial applies $M^{-1}J^\top I$ at the rear wrist, restricted to the free coordinates of the chosen architecture.

## 3. Cutting and material transport

An axial-by-azimuth grid stores the radius of each material sector. The blank has a first angular harmonic and additional waviness. Project the actual cutter tip onto the rocking axis to obtain axial position $x_t$. Subtract the bending centerline at $x_t$ to obtain radius $r_t$, outward normal $n$ and material azimuth $\psi_t=\operatorname{atan2}(z_t,y_t)-\theta$. The tangential direction is $Be_x\times n$. The difference of the tip and stock material-point velocities determines feed and contact power.

The local force law uses uncut chip area $f_{\rm rev}d$. Tangential load is $K_c f_{\rm rev}d+K_e d$, with a modified coefficient after the insert exchange. Radial and axial loads use force ratios, signed feed and inward rate damping. Depth is sampled ahead of the insert from the last actual surface in material coordinates. Equal tool and stock reactions change stock angular momentum and flexure and reach both driven supports. Unarmed intrusion activates a unilateral penalty.

The solver unwraps the shortest azimuth increment over each step and enumerates exactly the sector centers crossed in that interval. Linear time interpolation supplies the edge radius and axial position at each crossing. A finite nose envelope sets $r_{\rm edge}(\xi)=r_t+(\xi-x_t)^2/(2R_{\rm nose})$, with a bounded axial reach. Contact removes sector volume

$$
\Delta V=\tfrac12\Delta x\Delta\psi(r_{\rm old}^2-r_{\rm new}^2),\qquad
r_{\rm new}=\min(r_{\rm old},r_{\rm edge}).
$$

The target contour directs the part program. The stock geometry updates from the simulated $q,v$ and crossed azimuths. Previous cuts remain in the surface grid and alter the intercepted chip thickness on later revolutions.

Angular moments integrate $1,\cos\psi,\sin\psi,\cos^2\psi,\sin\psi\cos\psi,\sin^2\psi$ over each annular sector with radial powers $r^2/2,r^3/3,r^4/4$. Three-point Gauss quadrature integrates smooth axial basis products. When a sector changes, the next solve uses its new mass, inertia and modal stiffness. At separation the retained $q,v$ are continuous. The outgoing generalized momentum is $(M^--M^+)v$, and the outgoing mechanical energy is $E^--E^+$ evaluated at the same state. This assumes departing material initially carries the local motion of the parent stock.

## 4. Feedback and machining protocol

The 200 Hz controller holds its commands while explicit midpoint advances the plant. The independent RK4 integrator uses the same contact law and program gates. Motor power bounds are enforced at each mechanical integration stage. The state machine guards alignment, chucking, spindle speed, insert exchange, braking, pickup and release. Each transition uses the actual relative pose, speed or engagement fraction. Cutting motion can pause and retract on a selected actuator outage or overload.

The tool program specifies a bounded axial feed and radial cut depth. An inverse map splits horizontal travel between lower and upper tilt and preserves upper stroke authority. Local controllers track joint and position targets. Coordinated controllers also observe stock center and tilt. Full-system controllers use modal deflection and a short-rate compensation. The loader has a payload gravity term and collocated joint damping. The spindle uses bounded workpiece-speed trim and an integral state.

| Architecture | Motion coupling | Process feedback | Actuator allocation |
| --- | --- | --- | --- |
| Local | Block-diagonal arm feedforward | Station coordinates and local load | Independent clipping |
| Distributed | Cross-station inertia terms scaled by 0.45 | Shared stock center and tilt | Independent clipping |
| Central | Full arm inertia | Shared center, tilt and bending | Independent clipping |
| Hierarchical | Full arm inertia | Shared center, tilt and bending | Weighted box-constrained allocation |
| Rigid-bed | Locked lower pivots | Shared stock geometry | Independent clipping |

The hierarchical controller forms a generalized effort request $u_*$. On a constrained sample it approximately solves

$$
\min_u\|W^{1/2}M_a^{-1}(u-u_*)\|_2^2+\lambda\|u-u_*\|_2^2,\qquad
|u_i|\le \min(U_i,P_i/|\dot q_i|).
$$

The positive quadratic metric weights base-joint acceleration most heavily. A tripped motor has a zero-width box. Projected coordinate descent redistributes effort within the remaining envelope. The comparison uses absolute mechanical work $\int\sum_i|u_i v_i|dt$. The energy ledger uses signed motor work.

## 5. Stiffness, mode loss, and regenerative chatter

The loaded trim solves the free stock balance with both bearings engaged. Cyclic angle coordinates are quotiented while their rates remain. Derivatives of the full force solve produce a linearized system in the available coordinates. At each computed unstable eigenvalue, a numerical PBH rank check evaluates the smallest singular value of the augmented matrix. For closed-loop modes, matrix exponentiation gives the zero-order-hold plant over 5 ms. The discrete load observer augments the state. Disabling feedback on one station holds its equilibrium actuator effort while its contacts and ties continue to transmit force.

The relative radial displacement is $y=J_{\rm rel}\delta q$. An oriented force pair applied through the tool and material-point Jacobians gives transfer $H(z)=C(zI-A_d)^{-1}B_f$. Dynamic stiffness is $1/|H(e^{2\pi i fT_s})|$. The force direction contains the axial and tangential components of the finishing force ratios. The response therefore includes rocking and bending as well as tool compliance. The frequency dependence reflects feedback phase and inter-station coupling.

For one revolution $T=60/\mathrm{RPM}$, the local approximation $f=K_{\rm chip}[y(t-T)-y(t)]$ gives the crossing equation

$$
1+K_{\rm chip}H(e^{i\omega T_s})(1-e^{-i\omega T})=0.
$$

Force orientation and load-observer feedback are represented in the sampled linear system. The finite frequency grid gives candidate crossing gains and inverse peak response levels. These values characterize a scalar frozen-trim process. The full hybrid cycle uses actual surface memory, two independently moving edges, bounded inputs and changing stock properties.

The joint parameter search varies brace scale, the lower/upper tilt split, and relative feedback gain. It trades low-frequency compliance and peak compliance against brace scale. Seeded differential evolution samples the declared bounds, and its selected parameter set receives a separate complete-cycle rollout.

## Results

The nominal controller completes the 35.700 s cycle and removes 3,232 cm³. The stock mass drops from 14.224 to 10.411 kg, with final polar inertia approximately 0.0214 kg·m². The sampled radial tracking error is 0.721 mm RMS, with 0.627 RPM spindle error during cutting. The measured diameter taper is close to the programmed −102.86 mm/m slope. The contour metric uses radius and includes shoulder and groove transitions.

| Architecture | Contour RMS (mm) | Relative radial RMS (mm) | Roundness RMS PV (mm) | Mechanical work (J/cm³) |
| --- | ---: | ---: | ---: | ---: |
| Independent feedback | 1.599 | 1.308 | 0.460 | 0.743 |
| Distributed | 1.195 | 0.887 | 0.489 | 0.720 |
| Centralized | 1.086 | 0.721 | 0.471 | 0.709 |
| Hierarchical | 1.086 | 0.721 | 0.471 | 0.709 |
| Rigid-bed reference | 1.081 | 0.730 | 0.535 | 0.700 |

The rigid reference gives a slightly smaller contour error in this setup. Full-state coordination reduces the errors of the active machine relative to its independent controllers. The hierarchy and centralized clipping are nearly identical on the nominal path. Lower-frequency relative correction is more consequential here than effort redistribution. The 0.721 mm radial error and 3.813 mm absolute 3D displacement describe distinct outputs. In particular, part-following introduces world-space motion in response to stock sag.

- **Fixed trim.** The free machine has 24 unstable modes, with fastest growth 12.73 s⁻¹. The sampled closed loop is stable at the tested trim. Freezing any one station’s feedback produces a positive exponent between 4.93 and 10.22 s⁻¹.
- **Simultaneous cutting.** At matched programmed per-tool feed, single-side roughing takes the cycle to 40.02 s. The summed tool-force RMS in roughing is 2.176 N single-sided and 1.039 N with paired tools.
- **Disturbance.** A 3.4 N·s rear-wrist impulse and a 0.92 s front-elbow outage extend the cycle to 37.27 s. Roughing resumes 1.585 s after the trip. Final contour RMS rises to 1.269 mm. With independent effort clipping under the same outage, the front tower reaches slider overtravel and the trial stops.
- **Repeat machining.** The same stock goes through two complete passes in 69.20 s. The state machine retains material history and exchanges the insert again. The second finish path adds a 0.60 mm nominal skim.
- **Process limit.** The severe gain and feed case completes motion with 8.45 mm contour RMS. At 430 RPM and high feed, increasing cutting gain from 1.0 to 2.3 raises contour RMS from 2.54 to 4.98 mm. Mechanical completion alone is a poor machining criterion.
- **Parameter search.** The sampled compliance objective falls from 1124.47 to 1095.72. The selected design uses brace scale 0.307, tilt split 0.630 and feedback multiplier 1.043. Its full-cycle mechanical work is 0.682 J/cm³.
- **Discretization.** Using a 0.625 ms midpoint rollout as reference, the 2.5 and 1.25 ms steps differ by 0.262 and 0.172 mm RMS in the radial profile. The separate 1.25 ms RK4 profile differs by 0.119 mm. At 2.5 ms, the 57×20 and 225×80 grids differ from that reference by 0.345 and 0.285 mm RMS. Space and time errors interact near shoulder transitions.

The tabulated values are finite numerical observations. The exact pin embedding and the impulse energy identity hold for the stated model. The archive carries all scan points, actuator peaks, posture errors, constrained loads, and verification residuals.

## Verification

An independent energy oracle uses Rodrigues rotations and complex-step pose derivatives to form $M$. Finite differences give $h=\dot Mv-\tfrac12\nabla_q(v^\top Mv)+\nabla_qU$. This checks the spatial recursion at rest and at signed nonzero spin. Full-coordinate solves check the constrained acceleration, projected dynamics and virtual work of pin multipliers. Sector tests check volume and moments. The experiment also records signed motor work, damping, cutting work, fixture work, chip energy and disturbance energy.

The run archive includes four feedback architectures, a rigid-bed reference, bracing and steady-rest ablations, single-side roughing, repeated cycles, a combined impact and motor outage, material uncertainty, refinement in time and stock resolution, and a speed/feed/cutting-gain sweep. Equivalent link capsules are used for self-clearance. Measured surface errors use the mean of the actual angular radii in the cut region. Roundness is the peak-to-valley spread within each cross-section.

The model uses two transverse bending modes per plane, circumferentially averaged bending stiffness, rigid station links, and lumped transmissions. The cutting constants describe the benchmark stock and require calibration for a particular material and tool. Tool ownership changes between equal-mass inserts. The reduced fixture laws describe engagement load and slip without individual jaw tooth stresses. The computed chip volumes drive decorative chip paths in the lab.

## Run the laboratory

Open [web/index.html](web/index.html) in a WebGL 2 browser to replay the archived cases. The lab provides orbit, cut, axial and director views, synchronized viewports, slow playback, force vectors, trajectory overlays, sectional geometry and amplified bending. Violet markers indicate the commanded pose, and short amber segments show a constant-velocity prediction. The geometry and telemetry exports preserve the sampled sector grid and dynamic states.

Start the local server for parameter changes, full re-simulation and structure-and-feedback optimization. Open [the laboratory](http://127.0.0.1:8766/web/) after starting it.

## Reproduction

Use Python 3.12 and the pinned [requirements](requirements.txt) on Linux.

~~~bash
cd studies/pendulum-lathe
python -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
export OPENBLAS_NUM_THREADS=1

python experiment.py
python experiment.py --kick 3.4 --fault .92
python experiment.py --cycles 2
python experiment.py --architecture rigid
python analysis.py modes
python analysis.py
python tools/make_artifacts.py --jobs 4
python -m unittest discover -s tests -v
python server.py
~~~

The nominal seed is 314. The 25 Hz replay stores sector patches in integer micrometres. Frame columns use signed little-endian 32-bit deltas. Decode each column by cumulative summation and divide by its schema scale. Other recorded cases load on demand. The featured SVG uses a rotated playback index so machining appears on first display. The stored trajectory runs continuously from erection through unloading.

## References

- H. E. Merritt, “Theory of Self-Excited Machine-Tool Chatter,” *Journal of Engineering for Industry*, 87(4), 447–454, 1965. [DOI](https://doi.org/10.1115/1.3670861)
- “Generalized mechanics and dynamics of modulated turning,” *Journal of Materials Processing Technology*, 2022. [Publisher](https://www.sciencedirect.com/science/article/pii/S0924013622002205)
