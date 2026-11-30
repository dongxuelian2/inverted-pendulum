# Inverted Pendulum

A collection of independent inverted-pendulum models, mathematical analyses, control algorithms, and reproducible simulations. Each system has one canonical study directory containing its model, results, verification code, and demonstration where available.

## Studies

- **[Single cart-pole](studies/single-cart-pole/)** — implemented and numerically verified.
  - **Problem:** Swing a passive rigid rod from downward rest to upright using only a bounded horizontal cart force, then stabilize it and recover from a disturbance.
  - **Result:** Nonlinear dynamics, energy-shaping swing-up, acceleration-based pole placement, and a hybrid controller. The nominal run captures balance in 1.48 s with 1.012 m peak cart travel and 13.03 N peak force. Five deterministic scenarios pass the numerical checks.
  - **Artifacts:** [Model and derivation](studies/single-cart-pole/README.md) · [Interactive HTML](studies/single-cart-pole/demo.html) · [Tests](studies/single-cart-pole/test.js).
  
  ![Single cart-pole simulated swing-up](studies/single-cart-pole/demo.svg)

- **[Obstacle-constrained triple pendulum](studies/obstacle-constrained-triple-pendulum/)** — problem definition.
  - **Problem:** Move three serial passive/actuated links from downward rest to the upright configuration under base-torque, obstacle, and joint constraints.
  - **Scope:** Nonlinear dynamics, collision-free configuration space, constrained reachability, and trajectory optimization. See the study for the model conventions and research questions.

## Reproduction

Clone the repository and follow the instructions in the relevant study directory. The single cart-pole demo runs directly in a browser; its numerical tests run with Node.js 18+ on Linux, macOS, or Windows.

Each study is self-contained. The root index records actual results rather than planned features. See [AGENTS.md](AGENTS.md) for contribution conventions.
