# Jointless tensegrity inverted tower

**Result.** A two-storey, six-strut tower rises 149.45 mm from a compact twisted assembly while holding a 165 g top payload. Under a matched top impulse, winch feedback cuts peak node displacement from 27.47 to 13.65 mm. After a larger impulse and simultaneous cable loss, feedback restores the tower to a maximum node error of 0.75 mm.

## Construction and load path

Two three-strut prisms overlap vertically by 160 mm. The base and top ring radius is 270 mm, each module is 550 mm tall, and the nominal strut-to-strut ring twist is 158°. Every inter-member connection is a cable. Twenty-seven tension-only wires include horizontal rings, intra-module diagonals and nine ties across the overlap. Lower-prism top nodes sit above upper-prism bottom nodes. The interface ties pull upward on the latter while placing an equal downward load on the lower prism. The aluminum tubes transfer compression from one ring to the other. The three bottom nodes rest on a level surface through 0.44 kg ballast feet and a static friction coefficient of 0.82.

Each 0.125 kg strut has half its mass concentrated at each end, as for a tube with end fittings. Its axial spin is cyclic. Each of the three upper tips carries a 0.055 kg payload contribution. Feet remain in sticking contact in the accepted cases, as verified by positive normal forces and strict friction cones. The model assumes separate guides and eyelets wherever cables cross in projection. It checks centerline separation of the six rigid members.

## Nonlinear constrained dynamics and work

For cable e=(i,j), direction d_e=(q_j−q_i)/l_e, its extension is a_e=l_e−r_e. The motor acts on the rest length r_e. For an extended cable the measured force is max(0,k a_e+c ȧ_e), with stiffness 280 N/m and damping 1.6 N·s/m. When a_e≤0 the cable is slack. Cable deletion changes tension to zero and removes that member's stored energy. For each strut the holonomic constraint is C_e=(|q_j−q_i|²−L_e²)/2. Under sticking feet, with free-coordinate mass M, cable-length Jacobian A and strut Jacobian J,

```text
q̈ = M⁻¹(m g_world − AᵀT + Jᵀλ)
(J M⁻¹ Jᵀ) λ = −J M⁻¹(m g_world − AᵀT) − Ĵq̇.
```

Small linear drift terms are applied to the acceleration constraints. Positive λ_e L_e is strut compression. The ground reaction is the force required to keep the feet at rest. Based on 68 GPa modulus and tube radii 4.0 and 3.2 mm, the pin-ended Euler load is π²EI/L². Maximum recorded compression is 7.11% of the corresponding Euler estimate across the accepted rigid trials. The Euler check is specific to the ideal member geometry.

Mechanical energy sums node kinetic energy, gravitational potential and cable elastic energy ½k max(a_e,0)². Winch power is −T_e ṙ_e. The dashpot and tension cutoff dissipate (T_e−k max(a_e,0))ȧ_e. The verification integrates signed power, absolute power and losses continuously, accounting for both momentum injection and elastic energy lost on failure.

## Self-stress, modal structure and control

A linear equilibrium program chooses cable forces, positive strut compression and admissible foot forces at the designed pose. Its homogeneous static equilibrium matrix has a six-dimensional self-stress space. Projecting the mass-scaled stiffness onto the nullspace of the strut constraints leaves 21 coordinates. For member unit direction d, length l and signed tensile force f, the stiffness contribution is k ddᵀ+(f/l)(I−ddᵀ). This includes the negative geometric contribution from the compressed struts. The resulting lowest nominal squared natural frequency is 43.34 s⁻². An otherwise matched layout with just three vertical interface ties gives 26.12 s⁻² and winch acceleration rank 18. With interlaced ties the rank is 21. Full rank at trim gives a locally spanning acceleration input map. Operating forces remain bounded and unilateral.

The controller projects cable-force effects through the rigid constraints. Every 20 ms it solves a bounded least-squares allocation targeting shape and velocity error, with regularization toward nominal tensile forces. The inverse elastic law supplies rest-length requests. The winches follow with a 46 ms time constant and a 0.24 m/s rate limit. The compact deployment geometry keeps the bars clear by rotating the upper assembly 22° about the vertical before unwinding as it rises. Geometry provides rest-length references during this maneuver. All node positions follow the integrated dynamics. The load-positioning experiment moves the upper-prism target by 25 mm. Its measured maximum terminal node error is 10.47 mm.

| Experiment | Peak node error after the impulse | Final maximum node error | Absolute winch work |
|---|---:|---:|---:|
| Active deployment | — | 0.24 mm | 2.375 J |
| Fixed rest lengths, same compact initial condition | — | 197.93 mm | 0 J |
| Passive recovery, 0.085 N·s | 27.47 mm | 15.96 mm | 0 J |
| Active recovery, 0.085 N·s | 13.65 mm | 0.13 mm | 0.200 J |
| Active, 0.12 N·s and failed cable 14 | 20.24 mm | 0.75 mm | 0.355 J |

The deployed trajectory retains 28.87 mm minimum sampled rod centerline separation. The 24-point twist, prestress and topology sweep records the stiffness and force trade-off. Independent integration with RK45 agrees with DOP853 within 0.15 nm on the failure trajectory. A separate Radau model substitutes the aluminum tubes' finite axial stiffness and damping for rigid constraints. The matched impulse gives a 1.16 µm maximum node position difference from the rigid simulation. [Results](results.json) include each scenario, ground reactions, stiffness, buckling margin, and the energy ledger.

## Run the lab

From this study directory on Linux with Python 3.13:

```sh
python -m pip install -r requirements.txt
OPENBLAS_NUM_THREADS=1 python -m unittest discover -s tests -v
OPENBLAS_NUM_THREADS=1 python tools/make_artifacts.py
OPENBLAS_NUM_THREADS=1 python server.py
```

[Open the laboratory](web/index.html) for saved trajectories, or use the local simulation server to change the top impulse and the failed cable. Drag to orbit and scroll to zoom. Amber strut widths indicate compressive load. Mint cable widths indicate tension, and grey cables are slack or broken.
