# Liquid-sloshing inverted pendulum with an open tank

**Result.** Cart-only feedback takes the pendulum from hanging rest to upright at a 7.50 s planning deadline, then settles after a cart impulse. The half-full, phase-assisted run uses 15.22 J of absolute cart work versus 19.86 J with a strong slosh penalty. An independent 96-cell Eulerian replay gives 16.40 and 21.31 J, respectively. The highest reconstructed surface is 135.52 mm in the assisted Eulerian run, below the 148 mm rim.

## Geometry and operating envelope

A 0.90 kg cart moves horizontally. Its 0.54 m pivoted member carries a 0.12 kg tank. The arm and connection hardware are represented by 0.30 kg of uniform rod mass. A passive 0.68 kg balanced inertia assembly adds 0.24 kg·m² about the pivot along with its translational mass. An equal-pulley synchronous belt tied to a world-aligned pulley at the cart keeps the open tank level as the arm inverts. The belt constraint is ideal and unpowered. The tank footprint is 130 × 33 mm. Half fill is 74 mm of water at 998 kg/m³, or 0.317 kg. The paired rigid load places the corresponding mass at the moving tank datum. The cart permits ±28 N and 48 W in absolute mechanical power.

A regular bottom-supported free surface requires positive effective downward gravity. For the rigid payload at horizontal arm angle, the leading effective support is g[1−LP/I] plus a viscous term, with P the first mass moment and I the pivot inertia. Primary cart acceleration has zero first-order angular moment at that pose. The balanced inertia helps retain normal support and introduces no additional powered axis. The verified cases stay in the positive-depth, positive-support, non-spilling envelope. The solver checks fluid height, estimated wall base pressure below 3.45 kPa, fluid reaction below 14 N, and bounded cart travel. An attempted replay ends when it exits the modeled envelope.

## Free boundary and energy

Let (X_b,Z_b)=(x+L sin θ,L cos θ) be the translating tank bottom-center, with θ measured from upright. In tank coordinates `(ξ,z)`, relative fluid velocity is `(u,w)`. The incompressible Newtonian equations on the moving wet domain are

```text
∇·v = 0,
∂ₜv + v·∇v = −∇p/ρ + νΔv − (Ẍ_b, g+Z̈_b).
```

The side and bottom walls have no normal flow. A no-slip viscous wall law and stress matching to ambient air close the full continuum system. At the free surface z=h(ξ,t), the kinematic condition is hₜ+u h_ξ=w. Neglecting surface tension and air viscosity gives (−pI+2ρνD(v))n=−p_air n. In an inertial frame the fluid power balance has the wall-traction power input minus 2ρν∫D:D. The structural balance receives the opposite wall-traction power, so the coupled energy rate equals cart power minus mechanical and fluid dissipation. Its no-spill mass flux across the boundary is zero. The study uses a dissipative depth-column closure instead of resolving viscous boundary layers.

For the controlled model, label fluid columns by a∈[−W/2,W/2] and within-column height by b∈[0,h₀]. Approximate the material map by

```text
ξ = a + Σ η_k sin[kπ(a/W+1/2)],
J = ∂ξ/∂a,       z = b/J,       h = h₀/J .
```

Its determinant is exactly one. The sine basis fixes the end columns and the map keeps the bottom fixed. The world material velocity is (Ẋ_b+ξ̇,Ż_b−b J̇/J²). The integrated fluid kinetic and potential energies are ρB∫∫|v_world|²/2 and ρBg∫∫(Z_b+b/J), with B the breadth. With the dry rod and cart energies these yield a configuration-dependent mass matrix and the full nonlinear exchange of generalized momentum with the cart and arm. Relative-horizontal Rayleigh loss uses a 0.55 s⁻¹ effective damping rate. Wall pressure in the vertical-inertia replay follows the integrated vertical momentum equation at the wall, giving base pressure ρh(g+Z̈_b+ḧ/2). Fluid force on the tank is the negative rate of inertial fluid momentum with gravity included. The horizontal term contributes L cos θ times the measured force to the angular equation. The vertical reaction couples through −L sin θ.

## Controlled and independent models

Three column modes plus two structural coordinates define the optimization model. Hermite–Simpson constraints enforce the dynamics, a non-overflow envelope, power, and upright structural endpoints. The two wet objectives compare a strong modal-amplitude penalty with a lower penalty and a term rewarding phase-aligned angular work by the relative fluid motion. The sampled reference correction uses a Riccati recursion and terminal balancing feedback. Sensors reconstruct retained column displacement and speed from either model.

One independent NumPy implementation assembles all kinetic terms by quadrature with 8–12 modes, including vertical deformation inertia. It independently computes water height, fluid centroid, horizontal and vertical load and wall pressure. A second verifier advances mass and horizontal momentum in Eulerian cells, with reflective Rusanov fluxes, limited interface slopes and a third-order SSP integrator. It includes the equal-and-opposite momentum flux on the structure and conserves modeled water volume. It uses the hydrostatic pressure closure. The two implementations model different depth physics, so profile and power differences quantify closure sensitivity. These are column and shallow-water models within the wet, single-valued surface regime. In particular this compact tank has a moderately deep aspect ratio and the depth-averaged model is a comparison, with significant higher-mode dispersion errors. Breaking, overturning and overflow are outside these models.

| Load and control | Absolute cart work | Peak water depth | Peak base pressure |
|---|---:|---:|---:|
| Equal rigid mass | 14.00 J | — | — |
| Half full, penalty | 19.86 J | 123.48 mm | 2.67 kPa |
| Half full, phase assisted | 15.22 J | 125.62 mm | 2.72 kPa |
| Half full, assist and 0.018 N·s mid-swing impulse | 15.22 J | 126.63 mm | 2.73 kPa |
| 37.2% fill | 16.91 J | 112.48 mm | 2.15 kPa |
| 57.4% fill | 16.01 J | 131.26 mm | 3.17 kPa |

The matched assisted and inhibited runs transfer 1.98 and 1.24 J of **positive horizontal fluid-to-support work** over their full histories. Both also return energy to the liquid during other intervals. The dispersive assisted run uses 23.35% less cart work than the inhibited run. The equal rigid mass still uses the least work. The 8-to-12-mode refinement changes maximum arm angle by 0.33 mrad and peak surface height by 1.50 mm. At 48 and 96 Eulerian cells peak surface height differs by 1.68 mm and cart work by 0.038 J. The rigid-controller ablation leaves a larger residual wave and misses the declared acceptance tests.

For small-amplitude prescribed horizontal acceleration, mode j has wavenumber kⱼ=jπ/W and odd-mode forcing weight bⱼ=2/(jπ). The effective base inertia at angular frequency Ω is:

```text
m [1 + Σ bⱼ² Ω² / (Kⱼ − Mⱼ Ω² + i Dⱼ Ω)]
Mⱼ = (1 + h₀² kⱼ²/3)/2,      Kⱼ = gh₀ kⱼ²/2,      Dⱼ = 0.55/2.
```

The first pole and first undamped force zero are 2.28 and 2.86 Hz at half fill. Exact rectangular linear potential flow gives 2.38 Hz for the first frequency via ωⱼ²=gkⱼ tanh(kⱼh₀). The higher-mode disagreement is visible in the recorded dispersion table. [Results](results.json) give the frequencies, fluid work, independent mesh comparisons and all control outcomes. For rectangular sloshing in the shallow, nonlinear regime, see [Faltinsen and Timokha, JFM 470](https://www.imath.kiev.ua/~tim/PAPERS/JFM2002.pdf).

## Run the lab

From this study directory on Linux with Python 3.13:

```sh
python -m pip install -r requirements.txt
OPENBLAS_NUM_THREADS=1 python -m unittest discover -s tests -v
OPENBLAS_NUM_THREADS=1 python tools/make_artifacts.py
OPENBLAS_NUM_THREADS=1 python server.py
```

[Open the lab](web/index.html) for computed scenes or use the local server URL to vary fill and impulse. The animation shows the level tank, moving rod, free surface, liquid centroid and horizontal reaction. The root SVG adds a magnified view of the computed water profile. `optimize.py --help` exposes the constrained reference solver. The phase-assisted reference uses 90 intervals, 20 mm planning clearance, modal penalty 90, assistance weight 0.22 and the hardware dimensions above. The stored reference is available for warm starts.
