# Inverted Pendulum

A collection of inverted pendulum systems, nonlinear dynamics, and control algorithms.

## Studies

- **[Single cart-pole](studies/single-cart-pole/)**
  - **Problem:** Swing a passive rigid rod from hanging rest to upright using a bounded horizontal force; stabilize it and recover from disturbances.
  - **Result:** Energy shaping and acceleration-based pole placement achieve balance capture in 1.48 s, with 1.012 m peak travel and 13.03 N peak force.
  - [Interactive demo](studies/single-cart-pole/demo.html) · [Mathematics and results](studies/single-cart-pole/README.md) · [Tests](studies/single-cart-pole/tests/)

  ![Computed cart-pole swing-up](studies/single-cart-pole/demo.svg)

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
