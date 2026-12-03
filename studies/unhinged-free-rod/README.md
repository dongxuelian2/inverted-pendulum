# Unhinged free-rod manipulation

**Result.** A translating and pitching platform lifts a rod from flat rest, releases it and captures it upright at 0.900 s. From upright, a separate toss completes the end-over-end orientation reversal in 0.348 s, including 0.268 s of free flight, and catches the opposite tip. A lateral impulse after catch causes measurable kinetic sliding and return to rolling under feedback.

## Coordinates and contact mechanics

A planar rigid capsule has tip center spacing 0.420 m, tip radius 0.025 m, mass 0.160 kg and transverse inertia 0.002352 kg·m². The capsule geometry defines contact. The inertia is that of a slender rod with the specified center spacing. The platform has mass 1.45 kg, planar inertia 0.36 kg·m² and deck half-width 0.85 m. Three ideal acceleration servos drive the two orthogonal guide axes and pitch. Measured reactions are included when computing their applied forces and torque. The planar gantry admits both positive and negative world height. The origin is the initial deck. This avoids introducing an implicit ground collision during a downward catch.

The rod's configuration is (cₓ,c_z,θ), with θ measured from world +x. Let d(θ)=(cos θ,sin θ) and let k× mean a 90° counterclockwise rotation. The deck center is p, its unit tangent is t, and n=k×t points outward. For each tip sign s in {−1,+1}, the contact gap, contact-point lever and deck-relative slip are

```text
a_s = s h d(θ),                 g_s = n·(c+a_s−p)−r
b_s = a_s−r n,                 q_s = c+b_s
γ_s = t·(ċ+θ̇ k×b_s−ṗ−φ̇ k×(q_s−p)).
```

A contact belongs to the finite deck only when |t·(q_s−p)|≤0.85 m. The rigid body obeys m c̈ = m g_world + Σ(F_N n+F_T t) and Iθ̈ = Σ b_s×(F_N n+F_T t). Flight has zero contact force and constant spin. Unilateral contact requires g_s≥0, F_N≥0 and g_s F_N=0. On the active zero-gap manifold the code solves the acceleration-level normal equalities and a zero-slip row. Sticking uses |F_T|≤μ F_N. At a sliding contact F_T=−μ F_N sign(γ_s). A separate zero-slip event returns to the rolling mode. At the two-tip flat configuration the tangential rows agree. The combined tangential force may be distributed in proportion to each normal reaction.

At the detected landing root the position is continuous. The normal restitution law and tangential sticking or Coulomb sliding law are solved in momentum variables. If J stacks the tip's normal and tangent velocity rows, the effective impact matrix is J diag(m,m,I)⁻¹ Jᵀ + I₂/m_deck. Equal and opposite translation impulses reach the platform. The pitch guide holds its angle through the impact and supplies the constraint angular impulse at zero pitch rate. The default normal restitution is zero. Linear momentum accounting of the rod and deck closes at the collision. Contact dissipation is computed from the kinetic energy jump and the integral of −F_T γ_s during slip.

## Deployment, tossing and feedback

For flat deployment a smooth 90° deck pitch keeps both tips in contact while a positive normal reaction supports the rod. The translational inverse design uses ĉ̈=g_world+10.8n. During the 0.32 s coast, the plate retracts and rotates away from both capsule tips. A zero-gap root on the horizontal deck triggers capture. The high velocity of this large-motion deployment requires a gantry with adequate travel.

The toss first uses the rolling lower tip to develop 10.2 rad/s spin and 2.49 m/s upward center velocity. The proposed catch trajectory is a Hermite deck arc with an additional vertical shape term. An NLP optimizes the arc and **both** possible tip impulses, using nonnegative gaps, nonnegative impulses, a relaxed complementarity product, Coulomb cones, actuator acceleration bounds, angular-momentum cancellation and sampled flight clearance. The arc minimizes squared deck acceleration and normal impulse. The independent event replay uses the exact gap root and an unrelaxed collision solve. The verified active tip is the one opposite the takeoff tip. The rod rotates 156.51° in flight. The remainder of the half-turn takes place during launch contact.

The post-capture controller feeds back the measured rod tilt and spin and the plate position and horizontal speed. It uses a continuous Riccati equation on the rolling-contact linearization. A vertical servo regulates deck altitude and maintains a compressive normal reaction. At balance the nominal horizontal closed-loop spectral abscissa is −1.367 s⁻¹. The controller replans the catch from the measured release pose and velocity. An external lateral impulse in the tangent space of the active normal creates a deliberate slip transient after catch.

## Mechanical implications and verification

During two-tip flat contact on a level deck the normal-load difference balances the moment from deck friction at a height r. Maldistribution sufficient to unload one tip through translation alone requires μ≥h/r=8.4 in the ideal symmetric model. The pitch axis supplies a practical independent mechanism for initial deployment. Near upright the rolling effective tip inertia is I+m(h+r)². The angular stiffness term is −mgh, and the lateral acceleration input coefficient is m(h+r). A bilateral hinge at distance h+r instead has stiffness −mg(h+r). The open-loop growth rates for the rolling and hinged models are 5.428 and 5.742 s⁻¹. The hinge eliminates the normal-loss and slip modes by constraint. The friction cone of the unhinged tip limits admissible lateral force and permits deliberate ballistic release.

| Case | Catch time | Normal impulse | Absolute drive work |
|---|---:|---:|---:|
| Flat deployment | 0.900 s | 0.0432 N·s | 167.20 J |
| End-over-end toss, μ=0.78 | 0.348 s | 0.1423 N·s | 29.40 J |
| Toss with sliding disturbance, μ=0.78 | 0.348 s | 0.1423 N·s | 29.40 J |
| Toss with sliding disturbance, μ=0.42 | 0.348 s | 0.2642 N·s | 34.18 J |

Peak absolute actuator power is 518.2 W for deployment and 407.8 W for the toss. Work sums the absolute power of both translational axes and deck pitch. The imposed hardware maxima are 115 N, 125 N, 54 N·m and 620 W. The disturbed toss reaches 0.04375 m/s slip and transitions to rolling before balancing. A 0.35 N·s cap on normal impulse implies that a single upright tip cannot cancel the release spin at μ<0.2917. The measured contact-gap defect stays below 3×10⁻¹⁰ m. The combined momentum defect at impact stays below 10⁻¹⁵ N·s. Halving the deployment accounting step changes the energy ledger defect from 0.39 to 0.10 mJ. RK45 and DOP853 agree within 2×10⁻¹⁰ in the sampled disturbed trajectory. [Full measurements](results.json) include friction dissipation, signed energy closure and actuator load.

## Run the lab

From this study directory on Linux with Python 3.13:

```sh
python -m pip install -r requirements.txt
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python -m unittest discover -s tests -v
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python tools/make_artifacts.py
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python server.py
```

[Open the lab](web/index.html) for stored integrated trajectories. The local server replans the selected catch and integrates again with the selected friction or signed lateral impulse. The view follows the platform in translation. Both axes' world positions remain available as time series. The colored arrow displays the measured reaction and switches to pink in kinetic sliding.
