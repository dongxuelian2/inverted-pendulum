# Inverted Pendulum

A collection of inverted pendulum systems, nonlinear dynamics, and control algorithms.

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
