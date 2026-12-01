# Contact-implicit inverted pendulum with wall impacts

A single horizontal cart drive swings up a pendulum in a rigid corridor.
The endpoint pad can impact or slide along either wall. A second corridor
adds a sloping rigid obstacle. The optimizer selects wall use and the
independent plant determines the actual impact, continued support and
separation from its state.

![Computed wall contact and impact, slowed for visibility](animation.svg)

## Mechanical model

The configuration is $q=(x,\theta)$, with angle measured from upward
vertical and endpoint $r(q)=(x+L\sin\theta,L\cos\theta)$. A cart of mass $M$
carries a massless rod and point mass $m$. The generalized equation is

$$
H(q)\ddot q+b(q,\dot q)=
\begin{bmatrix}F\\0\end{bmatrix}
+\sum_i(J_{n_i}^T\lambda_i+J_{t_i}^T\tau_i),
$$

$$
H=\begin{bmatrix}M+m&mL\cos\theta\\mL\cos\theta&mL^2\end{bmatrix},
\quad
b=\begin{bmatrix}-mL\sin\theta\,\dot\theta^2+d_x\dot x\\
-mgL\sin\theta+d_\theta\dot\theta\end{bmatrix}.
$$

A convex corridor face has inward unit normal $n_i$, tangent $t_i$,
and gap $g_i=n_i^Tr(q)-\beta_i$. Differentiation gives the rows
$J_{n_i},J_{t_i}$. The allowed region is the intersection of the half-planes.
The optimizer bounds the pivot within the vertical faces. For the nominal
geometries the pivot lies in the sloping half-plane as well. The entire ideal
rod segment stays in the convex corridor when its endpoints satisfy the gaps.
A frictional tip pad is the contact point. The contact model resolves one
active face at a time.

During sliding, use $\tau=-\mu\lambda\tanh(J_t\dot q/v_s)$ with
$v_s=0.055$ m/s. This regularizes continuous Coulomb friction near zero.
For contact acceleration, write $a_0=H^{-1}((F,0)^T-b)$ and
$v_c=H^{-1}(J_n^T-\mu\tanh(J_t\dot q/v_s)J_t^T)$. Enforcing $\ddot g=0$
gives

$$
\lambda=-\frac{J_na_0+\dot J_n\dot q}{J_nv_c},
\qquad
\ddot q=a_0+v_c\lambda .
$$

A negative required reaction releases the contact. A hit starts when the
gap closes with negative normal velocity. For impulse $P=(P_n,P_t)$,
momentum balance and Newton restitution give

$$
\dot q^+=\dot q^-+H^{-1}J^TP,qquad
J_n\dot q^+=-eJ_n\dot q^-,\qquad P_n\ge0,\quad |P_t|\le\mu P_n .
$$

The impact solver tests sticking and both slip directions. It selects a
dissipative candidate with zero tangent speed for sticking or with the
saturated friction impulse opposing post-impact slip. For a zero
post-impact normal speed, the sign of the required continuous reaction
determines contact continuation.

With $E=\tfrac12\dot q^TH\dot q+mgL\cos\theta$, the smooth rate is
$\dot E=F\dot x-d_x\dot x^2-d_\theta\dot\theta^2+\tau J_t\dot q$.
The verifier tracks the precise energy loss of each impulse and changes
in energy from external kicks. Both drive work and impact dissipation are
reported separately.

| Quantity | Value |
| --- | ---: |
| Cart and tip mass | 0.72 kg, 0.24 kg |
| Rod length | 0.50 m |
| Cart force, speed and mechanical power budgets | 19 N, 2.9 m/s, 49 W |
| Wall reaction and normal impulse budgets | 36 N, 0.90 N·s |
| Nominal friction and restitution | 0.10, 0 |
| Matched left and right wall locations | −0.40 m, +0.27 m |

## Contact-implicit optimization and hybrid polishing

The initial search treats every face and time step as a candidate.
Normal impulse variables $P_{ik}$ obey $0\le P_{ik}\perp g_i(q_{k+1})\ge0$.
The free midpoint dynamics and the friction-dependent impulse update
advance the state. IPOPT solves a continuation in the bound
$P_{ik}g_i(q_{k+1})\le\varepsilon$ down to $10^{-8}$.
No wall, impact index or duration is specified. The collision-allowed
objective charges a small impulse cost. The contact-seeking seed allows
an impulse reward and imposes a minimum aggregate contact impulse.

The knot refinement splits each step into smooth flow and an
instantaneous velocity jump. Sustained load $N_{ik}$ and knot impulse
$P_{ik}$ are independent variables. The complementarity products are
$N_{ik}(g_{ik}+g_{i,k+1/2}+g_{i,k+1})$ and $P_{ik}g_{i,k+1}$.
A gated restitution residual, approaching preimpact velocity and
nonpositive kinetic-energy jump constrain an active impulse. The coarser
time-step solution initializes the solve. The corridor sequence is free
at every knot. Fine and coarse transcription candidates undergo the same
independent replay and physical budget checks.

The mode-union polishing solver compares every face, either slip sign
and the choices of immediate release or a sustained contact interval.
It optimizes the impact and release times as continuous variables.
Each free phase uses Hermite–Simpson collocation. A supported phase
eliminates cart position using $g_i=0$, propagates the remaining angle
dynamics, and enforces positive contact force up to the release. The
outgoing force makes the required reaction negative. The allowed-contact
selector compares verified clearance, time-stepping and polished
candidates. The contact-seeking selector requires a positive observed dwell.
The polished family permits one designated impact plus optional sliding.
Trajectories with other event sequences may arise in the free-mode
transcription or the independent replay.

The verifier propagates the state from hanging rest under cart force
and discrete time-varying Riccati feedback. It uses neither the planned
impulses nor planned contact switches. Root-located gaps, reaction signs
and the impulse law choose the actual sequence. A separate event at a
near-grazing gap minimum catches a short crossing that could otherwise
be missed inside an adaptive integration step. The terminal controller
stabilizes upright. An independently integrated trajectory must satisfy
actuator power, rail, gap, load, impulse and terminal error checks for
selection.

## Results

| Policy in the matched corridor | Absolute cart work (J) | Impacts | Supported slide | Peak normal reaction (N) |
| --- | ---: | ---: | ---: | ---: |
| Maintain clearance | 5.783 | 0 | 0 ms | 0 |
| Allow contact | 5.183 | 1 | 0 ms | 0 |
| Seek wall support | 6.003 | 1 | 24.0 ms | 1.41 |

The three candidates target the same 1.95 s swing deadline, with the
same plant, actuator and load budgets. Allowing a brief impact lowers
absolute cart work by 10.4% relative to the clearance policy. With the
clearance requirement reduced to 1 mm in the optimizer, the independent
no-contact replay uses 5.447 J, and the contact candidate still uses
4.8% less work. Sustained support costs more in this comparison and
reduces peak negative cart excursion from 0.336 m to 0.302 m.
The conclusion concerns the checked local solutions and the stated
corridor geometry.

The supported path dissipates about 0.0021 J at impact. The separate
oblique-face experiment reaches its sloping face at 1.77 s, with a
0.0491 N·s normal impulse. A velocity kick during the matched supported
launch can change the realized mode sequence while the feedback recovers
upright. [Results](results.json) include the disturbance and friction
sweeps and examples that exceed physical budgets. In particular the
coarse solution alone can understate the post-impact cart excursion.

The verification uses a rigid single-pad law and a regularized
continuous friction model. Simultaneous multiple-face contact is outside
the verifier's supported physical cases. A positive restitution setting
can rebound on replay. The one-impact polishing model uses a plastic
impact for immediate transition to a sustained sliding phase.

## Run the lab

[Open the replay](web/index.html) for contact slow motion, forces, energy
and impulse arrows. Start a local solver to change the walls, friction,
restitution or kick, or to reoptimize and verify the selected policy.

```sh
python -m pip install -r requirements.txt
OPENBLAS_NUM_THREADS=1 python server.py
```

Open [the live lab](http://127.0.0.1:8767/web/).

```sh
OPENBLAS_NUM_THREADS=1 python -m unittest discover -s tests -v
OPENBLAS_NUM_THREADS=1 python tools/make_artifacts.py
```

Tested with NumPy 2.3.5, SciPy 1.17.0 and CasADi 3.8.2. Tests compare
the symbolic and independent models, verify the rigid impulse law and
compare impact time, sustained support and work under separate DOP853
and RK45 integrators.

## Reference

- M. Posa and R. Tedrake, [Trajectory Optimization of Rigid-Body Dynamics with Contact](https://dspace.mit.edu/bitstream/handle/1721.1/124395/Posa12.pdf).
