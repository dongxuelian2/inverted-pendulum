# Single-input four- and five-link inverted pendulums

**Result.** A single fixed-base motor swings four and five passive serial links from completely hanging rest to upright in 4.00 s. Nominal motor work is 10.074 and 12.437 J. Both runs recover from signed midpoint distal impulses of 0.00025 N·m·s. A length and mass taper reduces five-link disturbed work to 10.490 J at the same total length, total mass, input limits and deadline.

## Arbitrary-order dynamics

Absolute link angle qᵢ increases from the downward vertical toward +x. The base joint has the only motor. Each subsequent joint is passive with viscous damping on the relative angular speed. Let eᵢ = (sin qᵢ, −cos qᵢ), uᵢ = ∂eᵢ/∂qᵢ, Lᵢ the link length, mᵢ the distributed mass, and Iᵢ = mᵢLᵢ²/12 the central moment of inertia. Forward recursion of hinge and center coordinates gives

```text
a₀ = 0,      aᵢ = aᵢ₋₁ + Lᵢ eᵢ,
cᵢ = aᵢ₋₁ + Lᵢ eᵢ/2,
ċᵢ = Σ_{j<i} Lⱼ uⱼ q̇ⱼ + Lᵢ uᵢ q̇ᵢ/2.
```

Define hᵢⱼ = Lⱼ for j<i, hᵢᵢ=Lᵢ/2, and hᵢⱼ = 0 for j>i. The equivalent backward recursion sums downstream masses Sᵢ=mᵢ+Sᵢ₊₁. It gives pᵢ=Lᵢ(mᵢ/2+Sᵢ₊₁), Hᵢᵢ=Lᵢ²(mᵢ/3+Sᵢ₊₁), and Hᵢⱼ=LᵢLⱼ (m_max(i,j)/2+S_{max(i,j)+1}) for i≠j. Here p=hᵀm and H=hᵀdiag(m)h+diag(I). The dense mass matrix is generated in O(n²) by Mᵢⱼ(q)=Hᵢⱼ cos(qᵢ−qⱼ). The velocity-quadratic term is Cᵢ=ΣⱼHᵢⱼ sin(qᵢ−qⱼ)q̇ⱼ². Since each Iᵢ is positive, M is positive definite at every real position. With the relative-angle difference operator R whose first row is e₁ᵀ,

```text
T = ½ q̇ᵀ M q̇,       V = g Σᵢ pᵢ(1−cos qᵢ)
M q̈ + C + g p ⊙ sin q + D q̇ = e₁ τ,     D = Rᵀ diag(0.001) R
Ė = τ q̇₁ − q̇ᵀD q̇.
```

Numerical replay uses the explicit C expression. The planner independently differentiates T with automatic differentiation. The midpoint distal kick adds eₙ J to generalized momentum, hence Δq̇=M⁻¹eₙJ. Its energy jump enters the power ledger.

The nominal dimensions extend the repository's fixed-base triple of lengths (0.70, 0.50, 0.35) m and masses (0.20, 0.15, 0.10) kg. The last two links add lengths 0.28 and 0.23 m and masses 0.080 and 0.065 kg. The only drive is 5 N·m, with an absolute power limit of 65 W. The 30 rad/s absolute joint-speed budget gives a centerline speed bound. Base angle belongs to [−4π, 4π], relative passive joint angles to [−2.98, 2.98] rad, and nonadjacent centerlines must separate by 12 mm.

## Upright modal structure and mechanical design

Linearization at q=π1 has M=H, D as above and negative gravity stiffness −K, with K=g diag(p). For the undamped system, Kϕ=λHϕ gives real growth rates ±√λ. A simple mode is reachable if ϕᵀe₁≠0. This follows by transforming to an H-orthonormal basis and applying the PBH test to each mode. For a repeated eigenvalue a single input can span at most one direction in that eigenspace. This criterion avoids forming powers of a dimensional state matrix. The nominal five-link chain has growth rates from 2.63 to 21.03 s⁻¹ and mass-matrix condition number 694.33 at upright. Sampled terminal feedback is computed on the damped full model.

The mechanical comparison evaluates 25 exponent pairs for length and mass taper with equal total length and mass. The chosen proxy is maximum undamped growth rate divided by the minimum mass-normalized modal input. The lowest sampled score comes from a 0.60 length exponent and 1.40 mass exponent. It reduces the largest growth rate to 19.03 s⁻¹ and condition number to 375.94. Re-solving the bounded swing for that geometry gives 10.490 J under the positive impulse, versus 12.429 J for the original five-link chain with the same impulse. Peak torque changes from 4.85 to 4.29 N·m. Since the taper changes gravitational energy, this is a geometry-plus-control comparison under fixed mass and length. The sampled proxy order carries no global optimality guarantee.

## Nonlinear planning and verified replay

The joint swing is transcribed with Hermite–Simpson defects at 170 intervals. The cost includes squared torque, a squared power penalty and a torque-rate penalty. No joint angle or velocity is changed by the controller. Warm-start separating directions impose linear-in-endpoint inequalities at each knot and midpoint. Independent segment intersection and endpoint-to-segment checks measure the actual replay clearance. Extending a sampled clearance between sample times subtracts 30·ΣLᵢ·Δt, using the absolute angular-rate budget and the summed maximum motion of the two independent centerlines. The rate budget itself is checked in dense numerical replay. This is a numerical verification with a conditional geometric bound.

The controller updates a correction at each collocation-grid interval. A discrete Riccati recursion along the trajectory provides the gain, starting from an upright stabilizing discrete Riccati solution. Under an actuator hold, the nominal torque is interpolated and the feedback offset remains constant. Torque saturation is intersected with the instantaneous power envelope. The independent verifier integrates the closed loop and the entire energy ledger with DOP853. Tight RK45 agrees to 4.3×10⁻⁹ rad in the positive-impulse five-link case. The nominal physical four- and five-link replays stay below 27.57 rad/s, and their budget-based centerline bounds are 0.267 and 0.199 m.

| Links | Nominal absolute work | Peak nominal torque | Peak nominal power |
|---:|---:|---:|---:|
| 1 | 1.405 J | 0.280 N·m | 1.960 W |
| 2 | 4.309 J | 1.058 N·m | 7.716 W |
| 3 | 7.765 J | 3.693 N·m | 44.068 W |
| 4 | 10.074 J | 4.027 N·m | 21.547 W |
| 5 | 12.437 J | 4.850 N·m | 23.184 W |

The deadline, bounds, first-link geometry, and integration procedure are matched across the size family. Peak torque and work rise in this sample. Peak power depends on the timing of the base motion and is nonmonotonic. Nominal and signed-disturbance traces are in [results.json](results.json). The same nominal torques without trajectory feedback fail the positive-impulse transfer for both higher orders. Those ablation runs report departures from the ideal model's operating envelope. The demonstrated disturbance scale is local to the computed swing. It gives no guarantee for a larger impulse or a different time or joint.

## Run the lab

From this study directory on Linux with Python 3.13:

```sh
python -m pip install -r requirements.txt
OPENBLAS_NUM_THREADS=1 python -m unittest discover -s tests -v
OPENBLAS_NUM_THREADS=1 python tools/make_artifacts.py
OPENBLAS_NUM_THREADS=1 python server.py
```

[Open the lab](web/index.html) for recorded trajectories. The local server integrates a new signed impulse for either chain. Each link's plotted energy includes translation of its center, spin about its center and gravitational potential. The root SVG uses the same clock for both swinging chains.

To re-solve the five-link planning problem using the released reference:

```sh
python -c 'import numpy as n; d=n.load("references.npz"); n.savez("/tmp/serial-seed.npz",x=d["x5"],u=d["u5"])'
OPENBLAS_NUM_THREADS=1 python optimize.py 5 4 170 /tmp/replanned.npz --seed /tmp/serial-seed.npz
```
