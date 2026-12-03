# Spatial double spherical inverted pendulum

**Result.** With a common 2.65 s deadline, 30 N vector force cap and elliptical workspace, a noncoplanar swing from double hanging rest uses 4.034 J versus 6.829 J for the planar solution. The spatial controller recovers from an oblique impulse on the distal tip and subsequently tracks the two-axis cart path within 7.62 mm. Both ball joints remain passive.

## Coordinates and full model

The cart position r and applied cart force f are horizontal two-vectors. Link directions s₁,s₂ are unit vectors in world axes, with +z upward. Link lengths are 0.52 and 0.37 m, masses 0.23 and 0.17 kg, and the cart mass is 0.74 kg. The rods are slender and transversely uniform. Motion about their own axes is omitted. Their centers are c₁ = (r,0)+l₁ s₁/2 and c₂ = (r,0)+l₁ s₁+l₂ s₂/2. The transverse inertia of rod j is Iⱼ = mⱼlⱼ²/12.

Let q = (r,s₁,s₂), h = [[l₁/2,0],[l₁,l₂/2]], p = hᵀm and H = hᵀ diag(m) h + diag(I). The kinetic and potential energies are

```text
T = ½ m_total |ṙ|² + Σ_j p_j (ṙ,0)·ṡ_j + ½ Σ_ij H_ij ṡ_i·ṡ_j
V = g Σ_j p_j s_jz.
```

The constant eight-dimensional mass matrix M is the Hessian of T in Cartesian velocities. In particular the H₁₂ contribution is l₁ l₂ m₂/2 in every spatial component. The damping matrix D represents relative direction-rate loss with Rayleigh function ½d_cart|ṙ|² + ½d_rod(|ṡ₁|²+|ṡ₂−ṡ₁|²). The coefficients are 0.09 kg/s and 0.002 kg·m²/s. Define constraint Cᵢ(q) = (|sᵢ|²−1)/2 and J = ∂C/∂q. The constraint reactions follow from the Schur complement:

```text
a₀ = M⁻¹([f;0;0] − ∇V − Dq̇)
λ = (J M⁻¹ Jᵀ)⁻¹ (−[|ṡ₁|²;|ṡ₂|²] − J a₀)
q̈ = a₀ + M⁻¹ Jᵀ λ.
```

This model covers S² × S², including chart poles. Constraint forces perform zero work since Jq̇=0. The power identity is Ė=f·ṙ−q̇ᵀDq̇. Horizontal momentum is the cart block of Mq̇ and obeys Ṗ=f−d_cart ṙ. A tip impulse j enters generalized momentum as (j_xy,l₁j,l₂j), followed by the mass-metric projection onto JΔq̇=0. The measured kinetic-energy jump is entered separately in the work ledger.

At upright the linearization has two identical transverse channels. Eliminating cart acceleration gives angular inertia Hₛ = H−ppᵀ/m_total, gravity curvature −g diag(p), and one force direction −p/m_total per plane. For a simple mode e of this symmetric generalized eigenproblem, modal excitation is proportional to eᵀp. The 27-model sweep varies distal length, mass and transverse inertia. It gives angular mass condition numbers from 4.13 to 95.64 and absolute modal couplings of at least 0.179 in the chosen mass normalization. This is a finite sweep of the undamped modal criterion. Sampled terminal feedback for the nominal damped model has spectral radius 0.9675.

## Optimization and feedback

Optimization uses two longitude/latitude coordinates per direction, s=(sin θ cos φ,sin φ,cos θ cos φ). A configuration map Q lifts the six chart coordinates. The chart mass is Q′ᵀ M Q′, and an additional term Q′ᵀ M Q″[ż,ż] accounts for chart curvature. The optimizer uses Hermite–Simpson defects, a smooth approximation to absolute mechanical work, small force and force-rate penalties, and tightened workspace radii of 1.02 and 0.78 m. The verified hardware ellipse has radii 1.10 and 0.85 m. The planar comparison uses exactly the invariant subspace y=φ₁=φ₂=0 with free x-axis force. Both solves use the same available cart-force norm and endpoint constraints. The tracking problem adds a penalized smooth two-axis target and solves for dynamically feasible angle and force trajectories between upright rest configurations.

The tracking controller linearizes along the computed trajectory, exponentiates each held-step linear system, and recurses the discrete Riccati equation from a terminal infinite-horizon solution. A saturated sampled correction is added to the interpolated feedforward. Replay starts from physical hanging rest with independent Cartesian dynamics and no normalization or state reset. The delivered work includes all cart force components via f·ṙ. A separate world-z angular momentum diagnostic includes each rod's orbital contribution about the cart and its spin about its center. During planar swing it is zero to numerical precision. In the spatial run the proximal and distal peaks are 0.0314 and 0.1221 kg·m²/s.

| Swing mode | Swing work | Peak cart force | Measured path error |
|---|---:|---:|---:|
| Planar | 6.829 J | 30.00 N | 7.62 mm |
| Spatial | 4.034 J | 15.81 N | 7.62 mm |
| Planar with oblique tip impulse | 7.945 J | 30.00 N | 46.89 mm |
| Spatial with the same impulse | 4.062 J | 15.42 N | 7.62 mm |

The midpoint tip impulse is (+0.017, −0.014, +0.009) N·s. On this horizon and hardware the computed spatial solution saves 40.9% nominal work and uses 52.7% of the force cap. It has 0.391 m peak transverse tip travel and max |(s₁×s₂)·e_z| of 0.373. The open-loop disturbed case leaves the allowed cart region. This benchmark compares feasible local solutions from the specified initial guesses.

Independent RK45 and DOP853 disturbed replays differ by under 0.3 nm in cart position. Max direction norm-squared defect is below 2×10⁻⁸ in the four feedback trials. Energy and horizontal momentum accounting and the 27 geometry cases are in [results.json](results.json).

## Run the lab

From this study directory on Linux with Python 3.13:

```sh
python -m pip install -r requirements.txt
OPENBLAS_NUM_THREADS=1 python -m unittest discover -s tests -v
OPENBLAS_NUM_THREADS=1 python tools/make_artifacts.py
OPENBLAS_NUM_THREADS=1 python server.py
```

[Open the lab](web/index.html) for recorded replays, or use the local server URL to change the distal mass and the signed tip impulse and solve the new initial-value problem. Drag to orbit and scroll to zoom. The stage trajectory, distal-tip spatial curve, joint geometry and applied cart force use recorded simulation geometry.

To resolve a swing NLP from a bundled warm start:

```sh
OPENBLAS_NUM_THREADS=1 python optimize.py 2.65 170 /tmp/spatial.npz \
  --area 1.02 .78 --seed spatial.npz
OPENBLAS_NUM_THREADS=1 python optimize.py 2.65 170 /tmp/planar.npz \
  --area 1.02 .78 --planar --seed planar.npz
```

The post-capture reference uses `optimize(Plant(), 280*2.65/170, 280, [1.02, .78], target=target)`,
where target samples `control.path(t-.45)[0]` at the 281 collocation knots.
