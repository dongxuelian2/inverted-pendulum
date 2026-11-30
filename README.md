# Inverted Pendulum

A collection of inverted pendulum systems, nonlinear dynamics, and control algorithms.

## Studies

- **[Single cart-pole](studies/single-cart-pole/)**
  - **Problem:** Swing a passive rigid rod from downward rest to upright using only a bounded horizontal cart force, then stabilize it and recover from a disturbance.
  - **Result:** Nonlinear dynamics, energy-shaping swing-up, acceleration-based pole placement, and a hybrid controller. The nominal run captures balance in 1.48 s with 1.012 m peak cart travel and 13.03 N peak force. Five deterministic scenarios pass the numerical checks.
  - **Artifacts:** [Model and derivation](studies/single-cart-pole/README.md) · [Interactive HTML](studies/single-cart-pole/demo.html) · [Tests](studies/single-cart-pole/test.js).
  
  ![Single cart-pole simulated swing-up](studies/single-cart-pole/demo.svg)

- **[Obstacle-constrained triple pendulum](studies/obstacle-constrained-triple-pendulum/)**
  - **Problem:** Move three serial passive/actuated links from downward rest to the upright configuration under base-torque, obstacle, and joint constraints.
  - **Scope:** Nonlinear dynamics, collision-free configuration space, constrained reachability, and trajectory optimization. See the study for the model conventions and research questions.
