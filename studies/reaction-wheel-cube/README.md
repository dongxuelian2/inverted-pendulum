# Reaction-wheel cube

A 0.15 m cube with three independent reaction wheels lifts from a face to
an edge and then to a vertex. An attitude controller holds the vertex,
steers yaw and recovers from a three-axis momentum kick. A separate ballistic
experiment resolves vertex impact and rebound with the same rigid-body inertia.

![Computed face, edge and vertex sequence](animation.svg)

## Rigid-body and wheel equations

$R\in SO(3)$ maps body coordinates to world coordinates. Its body angular
velocity is $\omega$ and $\dot R=R[\omega]_\times$. The integrator uses a
unit quaternion with body-rate kinematics. The wheel-axis columns of $A$
are fixed in the body, $J$ is the diagonal axial wheel inertia, and
$h=J\dot\psi$ is the body-relative axial wheel momentum. $\dot\psi$ is
relative rotor speed. The total angular momentum about a fixed support
point $c$ (body coordinates relative to the center) is

$$
H_b=I_L(c)\omega+Ah,qquad
I_L(c)=I_s(c)+AJA^T,qquad
I_s(c)=I_s(0)+m(\|c\|^2 I-cc^T).
$$

$I_s(0)$ includes carrier and wheel transverse inertia with the wheel axial
terms excluded. The rotors share the carrier center of mass. Motor or brake
torque $u$ acts internally on the absolute axial speed, with viscous relative
drag $d\dot\psi$. With $r=-c$ and $g_w=-g e_z$, the exact balances are

$$
I_L\dot\omega+A\dot h+\omega\times H_b=r\times R^Tmg_w+\tau_{\rm constraint},
\qquad
\dot h= u-d\dot\psi - J A^T\dot\omega.
$$

Eliminating $\dot h$ gives
$I_s\dot\omega=r\times R^Tmg_w-\omega\times H_b-A(u-d\dot\psi)+\tau_{\rm constraint}$.
A sticking vertex has no constraint moment about the contact point.
On an edge, $\omega=b\dot\vartheta$ for its body axis $b$. Project the
eliminated equation onto $b$ to recover the angular acceleration. The
remaining two components give the edge reaction moment. In free flight
$c=0$, gravity acts through the center, and $\ddot p=g_w$.

The kinetic energy about a sticking pivot is
$\tfrac12\omega^TI_s(c)\omega+
\tfrac12(\dot\psi+A^T\omega)^TJ(\dot\psi+A^T\omega)$.
Free flight adds $m|\dot p|^2/2$. Including $mg p_z$, the smooth energy
rate is $u^T\dot\psi-d\|\dot\psi\|^2$. During a brake phase, the negative
mechanical work of that channel is brake heat. The experiments integrate
net and absolute motor work and drag and brake losses separately.

| Property | Nominal value |
| --- | ---: |
| Side, total mass | 0.15 m, 0.61 kg |
| Carrier inertia per axis | 1.70 × 10⁻³ kg·m² |
| Axial wheel inertia per wheel | 1.10 × 10⁻³ kg·m² |
| Transverse wheel inertia per wheel | 0.30 × 10⁻³ kg·m² |
| Maximum relative rotor speed | 330 rad/s |
| Motor torque and power per wheel | 0.67 N·m, 85 W |
| Brake torque and power per wheel | 0.85 N·m, 150 W |
| Static and impulsive friction coefficient | 0.70 |

## Unilateral contact and impact

For ground vertices $v_i=p+Rc_i$, the gap is $e_z^Tv_i$.
The face preload keeps the four normal forces compressive by distributing the
required moment through a center of pressure inside the face. At release, the
motor reaction exceeds the moment that can be supported by the face about the
desired edge. The edge phase fixes its two vertices and uses the net reaction
$F=m(\ddot p-g_w)$. The transverse constraint moment $\tau$ in body axes
sets the load difference between endpoints to $-b\times\tau/a$, where
$a$ is the cube half-width. The equal division along the edge chooses one
feasible load distribution. At the second release, the opposite edge vertex
leaves the plane and the selected vertex stays fixed. Each release starts
from coincident support velocity. The computed paths verify $|F_t|\le\mu F_n$, $F_n\ge0$, and nonnegative gaps for the inactive vertices.

For a free vertex hit, $J_c=[I,-[Rc_i]_\times]$ maps the spatial twist to
vertex velocity and $M_c^{-1}=\operatorname{diag}(m^{-1}I, RI_s(0)^{-1}R^T)$.
The contact mobility is $W=J_cM_c^{-1}J_c^T$. A candidate impulse
$\Lambda$ changes the vertex velocity by $W\Lambda$. Sticking imposes zero
post-impact tangent velocity and Newton normal restitution. It is accepted
if $\Lambda_n\ge0$ and $\|\Lambda_t\|\le\mu\Lambda_n$. Otherwise a scalar
angle solve finds a saturated friction impulse opposing the post-impact
tangent velocity and rejects positive work at impact. Across the collision,
$\Delta h=-JA^T\Delta\omega$, which preserves the absolute axial momentum
of every wheel. This determines the correct inertia in the impulse solve.

The release sequence uses sticking point or edge support, with load
verification, and the ballistic case uses a separately event-located,
single-vertex impact. The lab rejects a sticking transfer when its contact
forces or gaps violate the model. It does not continue invalid paths as
compliant, multipoint bouncing motion.

## Launch, balance and saturation

A bounded preload on the face spins the rotors while the ground can supply
the external angular impulse. During lift, an opposed rotor torque can be
realized by a brake. The motor-only baseline commands the same 45° edge
rotation and $\arctan(1/\sqrt2)$ subsequent vertex rotation at the same
deadlines. The baseline waits during the preload interval to match elapsed
time. Each reference is quintic in rotation angle and is followed with
inverse nonlinear dynamics and feedback. The vertex controller uses
$\log(R^{-1}R_{\rm ref})$ and body-rate error, including the gyroscopic term,
and tracks an additional 0.28 rad world-yaw turn after capture.

With nonsingular tilted wheel axes, unconstrained allocation is unique.
Bounded allocation solves a three-variable residual least-squares problem
inside the torque and speed-dependent power limits with a small
wheel-usage penalty. The alternative clips the unconstrained commands.
Both agree when limits are inactive. A near-saturation allocator experiment
uses identical limits and a prescribed torque request to measure residual
under active bounds.

A fixed vertex cannot unload total vertical angular momentum because gravity
and the vertex reaction have zero moment about world vertical. To release
**horizontal** momentum, the balance controller leans the center of mass
slightly so gravitational torque opposes $H_{xy}$. To first order, choosing
$r_{xy}=\alpha e_z\times H_{xy}/(mg)$ gives
$\tau_{g,xy}=-\alpha H_{xy}$. The implementation saturates that lean and
ramps it in gradually. Vertical momentum remains conserved until a new
support configuration supplies a vertical-axis moment. Speeds are measured
and outward command is tapered near the rotor-speed cap.

## Results

| Launch and layout | Absolute motor work (J) | Peak motor power (W) | Brake heat (J) | Peak wheel speed (rad/s) |
| --- | ---: | ---: | ---: | ---: |
| Orthogonal, motor only | 72.64 | 47.04 | 0 | 185.64 |
| Orthogonal, preload and brake | 46.83 | 32.47 | 6.03 | 152.11 |
| Tilted, preload and brake | 42.74 | 33.02 | 5.54 | 157.86 |

The orthogonal brake run reaches vertex in 2.89 s, including 1.05 s of
preload, and retains a minimum friction reserve of 0.634 N. With a
three-axis angular kick in the corner phase, the final tilt is 0.34°.
Gravity-assisted unloading leaves 0.00227 N·m·s of total horizontal
momentum, versus 0.20683 N·m·s under upright hold. Unloading trades
temporarily greater tilt and motor work for momentum reserve. Its vertical
momentum drift after the impulse is below 10⁻⁷ N·m·s.

The airborne impact occurs at 0.11768 s. The impulse is approximately
$(-0.0791,-0.0861,0.8551)$ N·s and removes 0.3927 J.
[Detailed results](results.json) include ground load, torque, power, energy
residuals, allocation stress and inertia comparisons. These results describe
the specified simulations and their contact assumptions.

## Run the lab

[Open the WebGL replay](web/index.html) and drag to orbit the full cube and
rotors. Run the simulator to change wheel inertia, ground friction,
disturbance, allocation and restitution.

```sh
python -m pip install -r requirements.txt
OPENBLAS_NUM_THREADS=1 python server.py
```

Open [the live lab](http://127.0.0.1:8765/web/).

```sh
OPENBLAS_NUM_THREADS=1 python -m unittest discover -s tests -v
OPENBLAS_NUM_THREADS=1 python tools/make_artifacts.py
```

Validated with NumPy 2.3.5 and SciPy 1.17.0. Tests compare independent DOP853
and RK45 replays, verify the full angular-momentum equation projected onto
the edge, and check unilateral constraints, energy, Coulomb friction,
restitution and the separate rotor impact balance.

## Reference

- M. Gajamohan, M. Merz and I. Thommen, [The Cubli: A Cube That Can Jump Up and Balance](https://doi.org/10.1109/IROS.2012.6385896), IROS 2012.
