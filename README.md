# Inverted Pendulum

A collection of inverted pendulum systems, nonlinear dynamics, and control algorithms.

## Featured Study

### [Pendulum Lathe](studies/pendulum-lathe/)

Seven two-stage inverted pendulums carry the spindle, tailstock, two cutting tools, and handling stations. Their motors keep the structure upright while the machine loads a flexible blank, cuts a taper and groove, exchanges an insert, and unloads the part.

The continuous 35.70 s simulation removes 3.23 L of material. Coordinated control cuts contour RMS error from 1.60 mm with independent controllers to 1.09 mm. An impulse and front-elbow outage trial resumes roughing after 1.59 s.

[WebGL laboratory](studies/pendulum-lathe/README.md#run-the-laboratory) · [Mathematics and results](studies/pendulum-lathe/) · [Experiment data](studies/pendulum-lathe/results.json) · [Tests](studies/pendulum-lathe/tests/)

![Pendulum Lathe with computed mechanical motion, workpiece profile and telemetry](studies/pendulum-lathe/animation.svg)

## Studies

- **[Single inverted pendulum — fixed and cart bases](studies/single-cart-pole/)**
  - **Problem:** Swing a passive rigid rod from hanging rest to upright using a bounded horizontal force; stabilize it and recover from disturbances.
  - **Result:** Energy shaping and acceleration-based pole placement achieve balance capture in 1.48 s, with 1.012 m peak travel and 13.03 N peak force.
  - [Interactive demo](studies/single-cart-pole/demo.html) · [Mathematics and results](studies/single-cart-pole/README.md) · [Tests](studies/single-cart-pole/tests/)

  - **Matched experiment:** Fixed and cart bases both complete the four-second swing-up and midpoint-impulse recovery; absolute work is 1.40 and 4.24 J respectively.
  - [Synchronized replay and comparison](studies/single-cart-pole/README.md#matched-fixed-base-and-cart-base-experiment)

  ![Computed paired swing-up](studies/single-cart-pole/serial-animation.svg)

- **[Double serial inverted pendulum — fixed and cart bases](studies/double-serial-pendulum/)**
  - **Problem:** Swing two serial rods upright with only one base actuator, fixed torque or cart force.
  - **Result:** Both complete the four-second nominal swing-up and midpoint impulse recovery; absolute work is 4.74 J fixed and 9.02 J cart.
  - [Mathematics, reproduction and results](studies/double-serial-pendulum/README.md) · [Tests](studies/double-serial-pendulum/tests/)

  ![Computed paired double-pendulum swing-up](studies/double-serial-pendulum/serial-animation.svg)

- **[Triple serial inverted pendulum — fixed and cart bases](studies/triple-serial-pendulum/)**
  - **Problem:** Swing three serial rods upright with a single bounded input, including the fully passive cart-mounted chain.
  - **Result:** Both complete the four-second nominal swing-up and midpoint impulse recovery; absolute work is 7.11 J fixed and 20.49 J cart. The disturbed cart reaches its 30 N force limit.
  - [Mathematics, reproduction and results](studies/triple-serial-pendulum/README.md) · [Tests](studies/triple-serial-pendulum/tests/)

  ![Computed paired triple-pendulum swing-up](studies/triple-serial-pendulum/serial-animation.svg)

- **[Obstacle-constrained triple pendulum](studies/obstacle-constrained-triple-pendulum/)**
  - **Problem:** Swing three serial links from hanging rest to upright through a confined obstacle layout using only one bounded base torque.
  - **Result:** Direct collocation, multiple shooting and nonlinear sampled feedback achieve swing-up in 2.4–2.8 s across three obstacle layouts, with continuous numerical environment-clearance bounds of at least 1.5 mm. Both nonlinear feedback and TVLQR recover from a swing-phase impulse in the staggered-posts scene, where the open-loop baseline fails.
  - [Interactive lab](studies/obstacle-constrained-triple-pendulum/README.md#run-the-lab) · [Mathematics and results](studies/obstacle-constrained-triple-pendulum/README.md) · [Tests](studies/obstacle-constrained-triple-pendulum/tests/)

  ![Animated optimized swing-up in three obstacle layouts](studies/obstacle-constrained-triple-pendulum/animation.svg)

- **[Variable-length spring pendulum](studies/variable-length-spring-pendulum/)**
  - **Problem:** Compare fixed, passive spring and motorized telescoping rods with common swing-up endpoints and cart-drive limits.
  - **Result:** Active telescoping reaches upright in 1.05 s versus 1.28 s fixed and 2.00 s passive. At a common 2.50 s deadline the optimized active trajectory uses 3.03 J of absolute mechanical work across both drives, 33% less than the fixed rod.
  - [Interactive replay](studies/variable-length-spring-pendulum/web/index.html) · [Mathematics and results](studies/variable-length-spring-pendulum/README.md) · [Tests](studies/variable-length-spring-pendulum/tests/)

  ![Synchronized computed swing-up for fixed, passive and active modes](studies/variable-length-spring-pendulum/animation.svg)

- **[Kapitza pendulum and multi-link vibrational stabilization](studies/kapitza-pendulum/)**
  - **Problem:** Stabilize one-, two-, and three-link upright chains with a common bounded vertical excitation and recover after a finite disturbance.
  - **Result:** All six modes decay under the same 8 Hz waveform. An optimized third harmonic cuts three-link support work from 1,224.88 J to 1,070.34 J over the 10 s test. Bounded joint actuation launches all three systems from hanging rest.
  - [Interactive lab](studies/kapitza-pendulum/README.md#run-the-lab) · [Floquet map](studies/kapitza-pendulum/phase-map.svg) · [Mathematics and results](studies/kapitza-pendulum/README.md) · [Tests](studies/kapitza-pendulum/tests/)

  ![Synchronized nonlinear Kapitza stabilization](studies/kapitza-pendulum/animation.svg)

- **[Large-deformation flexible inverted pendulum](studies/large-deformation-flexible-pendulum/)**
  - **Problem:** Swing a continuous flexible rod upright with one cart motor while bounding material strain and structural loads.
  - **Result:** Exact-angle beam collocation and time-varying feedback reach upright from hanging rest at the 1.70 s design deadline. On the same beam, elastic-aware control reduces absolute cart work from 4.698 J to 4.590 J relative to bending-penalized control. The same feedback also recovers from a 63° initial end-to-end tangent-angle difference within actuator and strain budgets.
  - [Interactive lab](studies/large-deformation-flexible-pendulum/README.md#run-the-lab) · [Mathematics and results](studies/large-deformation-flexible-pendulum/README.md) · [Tests](studies/large-deformation-flexible-pendulum/tests/)

  ![Computed recovery from a substantially pre-bent beam](studies/large-deformation-flexible-pendulum/bent-animation.svg)

- **[Contactless six-axis magnetic inverted pendulum](studies/magnetic-levitation-inverted-pendulum/)**
  - **Problem:** Capture and track a free rigid rod using only currents in a fixed air-core coil array.
  - **Result:** An 18-coil array captures a 25.46° tilt from zero current and tracks a three-axis maneuver with 48° yaw. A finite winding-pack replay gives 2.01 mm peak tracking error after a physical off-center impulse.
  - [Interactive lab](studies/magnetic-levitation-inverted-pendulum/README.md#run-the-lab) · [Field, control and results](studies/magnetic-levitation-inverted-pendulum/README.md) · [Tests](studies/magnetic-levitation-inverted-pendulum/tests/)

  ![Computed six-axis magnetic capture and tracking](studies/magnetic-levitation-inverted-pendulum/animation.svg)

- **[Reaction-wheel cube](studies/reaction-wheel-cube/)**
  - **Problem:** Use three internal rotors to move a rigid cube from its face to an edge and a vertex while respecting unilateral contact and momentum limits.
  - **Result:** Preload and brake launch reaches vertex balance in 2.89 s and cuts peak motor power from 47.04 W to 32.47 W at matched deadlines. A controlled lean unloads horizontal momentum through gravity, and independent impact tests verify impulse, restitution and energy loss.
  - [3D interactive lab](studies/reaction-wheel-cube/README.md#run-the-lab) · [Mathematics and results](studies/reaction-wheel-cube/README.md) · [Tests](studies/reaction-wheel-cube/tests/)

  ![Computed three-dimensional face, edge and vertex transfer](studies/reaction-wheel-cube/animation.svg)

- **[Spherical inverted pendulum](studies/spherical-inverted-pendulum/)**
  - **Problem:** Swing a spherical pendulum upright and track a two-axis cart path under vector actuation and workspace constraints.
  - **Result:** In the restricted workspace, spatial optimization cuts absolute swing work from 14.29 J to 5.20 J at a common 1.70 s deadline. A spatial trajectory also reaches upright in 1.55 s and follows a two-axis curve within 1.5 cm after a transverse swing-phase kick.
  - [3D interactive lab](studies/spherical-inverted-pendulum/README.md#run-the-lab) · [Mathematics and results](studies/spherical-inverted-pendulum/README.md) · [Tests](studies/spherical-inverted-pendulum/tests/)

  ![Computed spatial swing-up and two-axis tracking](studies/spherical-inverted-pendulum/animation.svg)

- **[Contact-implicit inverted pendulum](studies/contact-implicit-pendulum/)**
  - **Problem:** Select wall impacts and supported motion during bounded cart-driven swing-up through a rigid corridor.
  - **Result:** Under a matched 1.95 s deadline, the independently verified impact-assisted candidate uses 5.18 J versus 5.78 J under strict clearance. A separate candidate uses 24 ms of sliding wall support and reduces peak negative cart excursion.
  - [Interactive lab](studies/contact-implicit-pendulum/README.md#run-the-lab) · [Mathematics and results](studies/contact-implicit-pendulum/README.md) · [Tests](studies/contact-implicit-pendulum/tests/)

  ![Computed impact and sliding-contact swing-up](studies/contact-implicit-pendulum/animation.svg)

- **[Unequal parallel double inverted pendulum](studies/unequal-parallel-double-pendulum/)**
  - **Problem:** Swing two independent passive rods upright with the same cart drive and characterize the equal-effective-length degeneracy.
  - **Result:** Joint optimization uses 5.12 J at the common 2.80 s deadline, versus 9.65 J for synchronization and 13.09 J for sequential capture. The equal-effective-length curve leaves an unstable difference mode at double upright.
  - [Interactive lab](studies/unequal-parallel-double-pendulum/README.md#run-the-lab) · [Controllability map](studies/unequal-parallel-double-pendulum/conditioning.svg) · [Mathematics and results](studies/unequal-parallel-double-pendulum/README.md) · [Tests](studies/unequal-parallel-double-pendulum/tests/)

  ![Computed shared-cart swing-up of unequal parallel pendulums](studies/unequal-parallel-double-pendulum/animation.svg)

- **[Spatial double spherical inverted pendulum](studies/double-spherical-inverted-pendulum/)**
  - **Problem:** Swing two passive spherical joints upright and track a two-axis cart path at bounded vector force.
  - **Result:** At the matched 2.65 s deadline, spatial swing work is 4.03 J versus 6.83 J for the planar solution. Spatial feedback recovers from an oblique tip impulse and tracks within 7.62 mm.
  - [3D interactive lab](studies/double-spherical-inverted-pendulum/README.md#run-the-lab) · [Mathematics and results](studies/double-spherical-inverted-pendulum/README.md) · [Tests](studies/double-spherical-inverted-pendulum/tests/)

  ![Computed noncoplanar two-link swing and oblique disturbance recovery](studies/double-spherical-inverted-pendulum/animation.svg)

- **[Single-input four- and five-link pendulums](studies/high-order-serial-inverted-pendulum/)**
  - **Problem:** Swing four and five passive serial links upright with one bounded fixed-base torque and explicit nonadjacent rod clearance.
  - **Result:** Both complete the 4.00 s transfers and recover from signed distal impulses. Absolute nominal motor works are 10.07 and 12.44 J. A matched five-link taper uses 10.49 J in the positive-impulse case.
  - [Interactive lab](studies/high-order-serial-inverted-pendulum/README.md#run-the-lab) · [Mathematics and results](studies/high-order-serial-inverted-pendulum/README.md) · [Tests](studies/high-order-serial-inverted-pendulum/tests/)

  ![Computed four- and five-link single-input swing-ups](studies/high-order-serial-inverted-pendulum/animation.svg)

- **[Unhinged free-rod manipulation](studies/unhinged-free-rod/)**
  - **Problem:** Deploy a free rod from flat rest and toss, catch, and balance it through unilateral platform contact.
  - **Result:** Flat deployment captures upright at 0.900 s. A separate end-over-end toss catches the opposite tip in 0.348 s and returns to rolling after a lateral impulse.
  - [Interactive lab](studies/unhinged-free-rod/README.md#run-the-lab) · [Contact mechanics and results](studies/unhinged-free-rod/README.md) · [Tests](studies/unhinged-free-rod/tests/)

  ![Computed deployment, release, free flip and catch](studies/unhinged-free-rod/animation.svg)

- **[Self-reconfigurable modular inverted pendulum](studies/modular-reconfigurable-pendulum/)**
  - **Problem:** Split five modules into independently supported subchains, maneuver, and rejoin through a mechanically admissible latch event.
  - **Result:** The two- and three-link assembly re-docks serially at 3.046 s and reaches the parallel socket at 3.426 s. The separated serial transfer travels 0.582 m from its socket and uses 15.21 J. The matched fixed topology prevents that excursion.
  - [Interactive lab](studies/modular-reconfigurable-pendulum/README.md#run-the-lab) · [Measurements](studies/modular-reconfigurable-pendulum/results.json) · [Tests](studies/modular-reconfigurable-pendulum/tests/)

  ![Computed split and parallel docking](studies/modular-reconfigurable-pendulum/animation.svg)

- **[Inverted pendulum on a flexible tightrope](studies/tightrope-inverted-pendulum/)**
  - **Problem:** Move a balancing trolley on an elastic 3D cable while accounting for wheel traction, wave excitation, and anchor work.
  - **Result:** The wave-aware traversal reaches within 7.4 mm of the 3.90 m target. Doubling spatial resolution changes the terminal position by 3.4 mm and peak calculated wheel normal load by 0.69 N.
  - [Interactive lab](studies/tightrope-inverted-pendulum/README.md#run-the-lab) · [Measurements](studies/tightrope-inverted-pendulum/results.json) · [Tests](studies/tightrope-inverted-pendulum/tests/)

  ![Computed travel and cable tension](studies/tightrope-inverted-pendulum/animation.svg)

- **[Multi-rod robotic juggling and dynamic balancing](studies/multi-rod-juggling-pendulum/)**
  - **Problem:** Repeatedly release, flip and regrasp three independently flying rods using one shared actuator bus.
  - **Result:** The staggered schedule completes 11 measured captures while drawing at most 162.3 W. A delayed intercept update recovers all 11 captures after an impulse. The matched fixed intercept misses its disturbed rod.
  - [Interactive lab](studies/multi-rod-juggling-pendulum/README.md#run-the-lab) · [Measurements](studies/multi-rod-juggling-pendulum/results.json) · [Tests](studies/multi-rod-juggling-pendulum/tests/)

  ![Computed staggered rod juggling](studies/multi-rod-juggling-pendulum/animation.svg)

- **[Granular-material-filled inverted pendulum](studies/granular-filled-inverted-pendulum/)**
  - **Problem:** Swing a cavity upright and quantify reciprocal loads and dissipation as a bed of grains redistributes.
  - **Result:** The 28-disc bed's center moves 0.380 m within the shell, with 1.77 J in contact heat and 12.65 J in absolute motor work. The matched barotropic fluid requires 12.28 J.
  - [Interactive lab](studies/granular-filled-inverted-pendulum/README.md#run-the-lab) · [Measurements](studies/granular-filled-inverted-pendulum/results.json) · [Tests](studies/granular-filled-inverted-pendulum/tests/)

  ![Computed grain redistribution](studies/granular-filled-inverted-pendulum/animation.svg)

- **[Hopping spring-leg inverted pendulum](studies/hopping-spring-leg-pendulum/)**
  - **Problem:** Generate a stable periodic hop and execute repeated landings on uneven terrain using bounded leg and rotor actuation.
  - **Result:** The symmetric orbit has a 0.937 m apex and a translation-reduced Floquet spectral radius of 0.962. The forward policy completes ten landings through a course with platforms up to 0.32 m.
  - [Interactive lab](studies/hopping-spring-leg-pendulum/README.md#run-the-lab) · [Measurements](studies/hopping-spring-leg-pendulum/results.json) · [Tests](studies/hopping-spring-leg-pendulum/tests/)

  ![Computed continuous hopping on tiered platforms](studies/hopping-spring-leg-pendulum/animation.svg)

- **[Wave-driven floating-platform inverted pendulum](studies/floating-platform-inverted-pendulum/)**
  - **Problem:** Swing up on a free floating hull and hold world upright under irregular directional waves.
  - **Result:** The matched irregular sea produces RMS world lean of 28.0 mrad with pendulum-only feedback, 7.76 mrad with joint feedback, and 2.11 mrad with wave prediction. The prediction requires 101.3 J on the electrical proxy versus 5.16 J for joint feedback.
  - [Interactive lab](studies/floating-platform-inverted-pendulum/README.md#run-the-lab) · [Measurements](studies/floating-platform-inverted-pendulum/results.json) · [Tests](studies/floating-platform-inverted-pendulum/tests/)

  ![Computed floating hull and wave motion](studies/floating-platform-inverted-pendulum/animation.svg)

- **[Large-scale networked inverted pendulum array](studies/networked-pendulum-array/)**
  - **Problem:** Capture and synchronize mechanically coupled pendula with sparse drive, communication delay and link/motor outages.
  - **Result:** A 100-rod grid recovers from a combined outage to 1.44 mrad RMS angle error. A 150-rod ring balances using 98 feedback coordinates. The one-motor symmetric ring retains a rigorously blocked unstable mode.
  - [Interactive lab](studies/networked-pendulum-array/README.md#run-the-lab) · [Measurements](studies/networked-pendulum-array/results.json) · [Tests](studies/networked-pendulum-array/tests/)

  ![Computed ring propagation and synchronization](studies/networked-pendulum-array/animation.svg)

- **[Spherical-wheel inverted pendulum on curved terrain](studies/spherical-wheel-inverted-pendulum/)**
  - **Problem:** Balance and steer an internally driven ball robot while enforcing rolling geometry and contact limits.
  - **Result:** Terrain-aware feedback reduces RMS path error from 0.513 m to 0.060 m against a matched controller designed on flat ground. An independent regularized contact law changes the RMS error by about 7 µm.
  - [Interactive lab](studies/spherical-wheel-inverted-pendulum/README.md#run-the-lab) · [Measurements](studies/spherical-wheel-inverted-pendulum/results.json) · [Tests](studies/spherical-wheel-inverted-pendulum/tests/)

  ![Computed ball rolling and terrain-aware tracking](studies/spherical-wheel-inverted-pendulum/animation.svg)

- **[Jointless tensegrity inverted tower](studies/tensegrity-inverted-tower/)**
  - **Problem:** Deploy a two-storey cable-connected tower and recover from load disturbances and cable loss.
  - **Result:** Tension-only winches raise the loaded structure by 149.45 mm and halve peak deflection at a matched impulse. Simultaneous cable loss and a stronger impulse leave 0.75 mm final node error.
  - [3D interactive lab](studies/tensegrity-inverted-tower/README.md#run-the-lab) · [Mathematics and results](studies/tensegrity-inverted-tower/README.md) · [Tests](studies/tensegrity-inverted-tower/tests/)

  ![Computed tensegrity deployment](studies/tensegrity-inverted-tower/animation.svg)

- **[Liquid-sloshing inverted pendulum](studies/liquid-sloshing-inverted-pendulum/)**
  - **Problem:** Swing a half-full open tank upright with one cart motor while bounding water height and fluid loads.
  - **Result:** Phase-assisted control cuts matched cart work from 19.86 to 15.22 J. The 96-cell Eulerian replay confirms the savings and keeps the highest water depth at 135.52 mm, 12.48 mm below the rim, within the wet, single-valued free-surface model.
  - [Interactive lab](studies/liquid-sloshing-inverted-pendulum/README.md#run-the-lab) · [Fluid model and results](studies/liquid-sloshing-inverted-pendulum/README.md) · [Tests](studies/liquid-sloshing-inverted-pendulum/tests/)

  ![Computed free-surface and center-of-mass motion](studies/liquid-sloshing-inverted-pendulum/animation.svg)
