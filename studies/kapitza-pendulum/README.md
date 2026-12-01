# Kapitza pendulum and multi-link vibrational stabilization

A single commanded vertical displacement drives independent chains of one, two,
and three serial links. The same waveform must stabilize every upright mode of
all three chains. The nonlinear experiments include an angular-velocity impulse
and a joint-driven transfer from exact hanging rest.

![Computed simultaneous stabilization](animation.svg)

## Nonlinear equations

Angles $q_i$ are absolute and measured from upward vertical toward the right.
The rods are massless, each length is 0.25 m, and the point masses at the first,
second, and third tips are 0.36, 0.045, and 0.006 kg. The shorter systems use the
corresponding prefixes. The support mass is 0.35 kg. The horizontal origin is
fixed and upward translation $y(t)$ is prescribed. Gravity is 9.81 m/s².

Write $s_i=\sum_{k\ge i}m_k$, $c_i=s_i l_i$,
$H^0_{ij}=s_{\max(i,j)}l_i l_j$ and
$H_{ij}=H^0_{ij}\cos(q_i-q_j)$. The height of tip $k$ equals
$y+\sum_{i\le k}l_i\cos q_i$. Expanding the Cartesian kinetic and potential
energies gives, with total translated mass $m_T$,

$$
T=\tfrac12\dot q^T H(q)\dot q - \dot y\sum_i c_i\sin q_i\dot q_i
  +\tfrac12m_T\dot y^2,
\qquad V=g\bigl(m_T y+\sum_i c_i\cos q_i\bigr).
$$

The positive-definite Rayleigh matrix $D=0.65H^0$ represents coupled viscous
damping in absolute angles. Joint torque $u_i$ acts on the relative angle
$q_i-q_{i-1}$, with $q_0=0$. The matrix $B=I-\operatorname{superdiag}(1)$
maps motor torques to generalized forces. Applying the Euler–Lagrange
equations to $T-V$ gives

$$
H(q)\ddot q + C(q,\dot q) + D\dot q - (g+\ddot y)c\odot\sin q=Bu,
\qquad
C_i=\sum_j H^0_{ij}\sin(q_i-q_j)\dot q_j^2.
$$

Taking the vertical momentum derivative of the complete translated system gives
the motor force
$F_y=m_T(g+\ddot y)-\sum_i c_i(\cos q_i\dot q_i^2+\sin q_i\ddot q_i)$.
Hence the **inertial** energy satisfies
$\dot E=\dot yF_y+u^T B^T\dot q-\dot q^TD\dot q$.
The numerical balance adds the exact energy jump associated with the imposed
velocity kick. The reported drive cost is the integral of absolute mechanical
power per drive, summed across drives. Electrical losses depend on hardware.

## Exact modal reduction

At $q=0$, diagonalize $(\operatorname{diag}(c),H^0)$ with an
$H^0$-orthonormal basis. The scalar modes satisfy

$$
\ddot z+\gamma\dot z=\lambda(g+\ddot y)z,
\qquad \gamma=0.65\ \mathrm{s}^{-1}.
$$

The basis is constant for **any** excitation profile. The linear common
stability region is the intersection of the scalar bands for all six
generalized eigenvalues. The three-link rates are approximately 2.571, 4.549,
and 7.079 m⁻¹. Prefix masses grade the inertia, which keeps the fastest modal
rate close enough to the slowest to admit simultaneous stabilization at
moderate frequency.

For waveform period $P$, integrate the $2\times2$ fundamental matrix of each
mode from identity. Liouville's formula gives
$\det\Phi(P)=\exp(-\gamma P)$. For a target multiplier bound $r>0$, both
eigenvalues have modulus smaller than $r$ exactly when the degree-two Jury
conditions hold:

$$
1 - d>0,\qquad 1 + d > |s|,
\quad d=\det\Phi(P)/r^2,\quad s=\operatorname{tr}\Phi(P)/r.
$$

For $r=1$ these inequalities give the linear stability test. Strict decay of
all modes implies local exponential stability of the smooth nonlinear
periodic system. Neither the radius of the nonlinear basin nor recovery from
a finite kick follows from the multiplier test.

## Averaging and finite frequency

Write $y=P\,Y(t/P)$, so the support speed stays fixed as $P$ decreases. In the
linear mode use $z=(1+\lambda y)Z$ to split off the leading fast motion.
The terms linear in $y,\dot y,\ddot y$ have zero mean. The quadratic fast
correction is $\lambda^2\langle y\ddot y\rangle Z
=-\lambda^2\langle\dot y^2\rangle Z$. The leading slow equation is

$$
\ddot Z+\gamma\dot Z +
\lambda(\lambda\langle\dot y^2\rangle-g)Z=0.
$$

The averaged threshold depends on the slowest mode alone. Finite-frequency
Floquet analysis also produces upper boundaries from parametric resonance.
For a sinusoid at 7 Hz and 75 mm, the averaged model predicts decay for all
three links while the exact fastest mode has positive growth. The
[result table](results.json) compares the two exponents with the speed scale
held fixed at higher frequencies. The plotted boundary uses the optimized
third-to-first harmonic ratio throughout.

![Common finite-frequency stability map](phase-map.svg)

## Drive and control

The support waveform is
$y=a\cos(\omega t)+b\cos(3\omega t)$
and $\langle\dot y^2\rangle=\omega^2(a^2+9b^2)/2$.
The search minimizes the mean absolute mechanical power at the upright
three-link support, using three SLSQP initializations per waveform family.
The tested frequency range is 8–12 Hz. Each sampled cycle must satisfy
0.12 m displacement, 3.6 m/s speed, 190 m/s² acceleration and 330 W power
limits. The optimizer uses a multiplier bound $r=\exp(-0.2P)$ with an
additional 5% trace margin. The inequalities include generalized rates at
the nominal lengths and uniform length perturbations of ±3.5%.
The search returns local candidates. Nonlinear budget checks use the
actual support force along the trajectory.

For hanging-to-upright transfer, every joint starts at rest. An inverse-dynamics
controller tracks a two-second quintic angle reference, with absolute-angle
feedback and joint torque clipping at 2 N·m. The vertical drive is zero
during this transfer and ramps in over 0.6 s. The feedback ablation uses
$B^{-1}H^0(-22\sin q-5\dot q)$ with the same joint torque bound. It is
available as a separate operating scenario. Exact hanging rest is itself
a solution of the vertically forced equations with zero joint input, so a
joint action provides the symmetry-breaking launch.

## Numerical results

Both fitted waveforms stabilize all six modes at 8 Hz, with nominal growth
of −0.325 s⁻¹. The sinusoid uses a 62.991 mm fundamental. The optimized
wave uses a 62.832 mm fundamental and a 1.374 mm third harmonic.
For the nonlinear three-link kick experiment, the third harmonic changes
absolute support work from 1,224.88 J to 1,070.34 J (−12.6%) and peak
support power from 206.56 W to 200.94 W. A separate assisted run adds
0.013 J of joint work and drives the final angle below 0.01°.

| Links | Final offset, vibration (°) | Final offset, launch (°) | Launch joint work (J) | Peak launch torque (N·m) |
| --- | ---: | ---: | ---: | ---: |
| 1 | 0.52 | 0.37 | 1.87 | 0.93 |
| 2 | 0.23 | 0.14 | 2.37 | 1.18 |
| 3 | 1.16 | 2.36 | 2.48 | 1.23 |

Across the tested waveforms, independent monodromy integration differs
from the 512-step RK4 matrix by less than 2.3 × 10⁻⁹ in every entry.
A uniform ±10% length sweep at 110% nominal mass preserves the
negative linear growth on the five sampled geometries. The largest
finite perturbation recoverable by the open-loop excitation depends on
the phase and initial state.

[results.json](results.json) reports separate energy and actuator metrics for
each chain and scenario. The synchronized comparisons start at alternating
±0.075 rad offsets and apply an alternating ±0.35 rad/s velocity kick at
3.7 s. The unstable case uses half of the optimized fundamental amplitude
and no third harmonic. The tabulated final angle is the largest wrapped
angle at 10 s. The late stroboscopic envelope includes both angle and
velocity, sampled at the same phase of the drive to account for micromotion.

## Run the lab

Open [web/index.html](web/index.html) for synchronized reference replays,
the Floquet map, and scrubbed time histories. The local solver uses the
same Python implementation as the tests.

```sh
python -m pip install -r requirements.txt
python server.py
```

Open [the local lab](http://127.0.0.1:8763/web/) to recompute all three chains
after changing the waveform, starting angle, or disturbance.

```sh
OPENBLAS_NUM_THREADS=1 python -m unittest discover -s tests -v
OPENBLAS_NUM_THREADS=1 python tools/make_artifacts.py
``

The numerical reference uses NumPy 2.3.5, SciPy 1.17.0 and Matplotlib 3.10.8.
Validation includes finite-difference recovery of the modal linearization,
independent adaptive integration of the fixed-step Floquet flow, the exact
determinant identity, and independent RK45 integration of the nonlinear
DOP853 trajectory. The work quadrature is compared separately from state
error because absolute power has cusps at zero crossings.

## References

- D. J. Acheson, [A pendulum theorem](https://www.fermatslibrary.com/s/a-pendulum-theorem), 1993.
- A. R. Champneys and W. B. Fraser, [Resonance tongue structure and the inverted pendulum](https://research-information.bris.ac.uk/ws/files/2995857/bcanm_99r6.pdf).
