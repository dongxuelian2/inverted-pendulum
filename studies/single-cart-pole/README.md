# Single cart-pole

A uniform rigid rod mounted on a force-actuated translating cart. The pendulum hinge is passive. The upright equilibrium is at zero angle.

![Computed swing-up and stabilization](demo.svg)

Open [demo.html](demo.html) locally in a browser. Select swing-up, upright perturbation, or impulse recovery, change the force limit, and recompute. The SVG above is generated from the nominal simulation; the interactive page computes its own trajectory.

## Model

Use the state $z=(x,v,\theta,\omega)$ with $v=\dot x$, $\omega=\dot\theta$, and angle measured clockwise from the upward vertical. The rod center of mass is $(x+l\sin\theta,l\cos\theta)$, where $l=L/2$. For rod mass $m$, cart mass $M$, and rod length $L$, the pivot inertia is $J=mL^2/3$.

The kinetic and potential energies are

$$
T=\frac12(M+m)v^2+mlv\omega\cos\theta+\frac12J\omega^2,\qquad
V=mgl\cos\theta.
$$

Applying the Euler–Lagrange equations with horizontal force $F$, cart viscous damping $b$, and hinge viscous damping $d$ gives

$$
\begin{bmatrix}M+m&ml\cos\theta\\ml\cos\theta&J\end{bmatrix}
\begin{bmatrix}\dot v\\\dot\omega\end{bmatrix}
=
\begin{bmatrix}
F-bv+ml\omega^2\sin\theta\\
mgl\sin\theta-d\omega
\end{bmatrix}.
$$

The determinant is at least $(M+m)J-m^2l^2=mL^2(M/3+m/12)>0$. The full energy balance is $\dot T+\dot V=Fv-bv^2-d\omega^2$.

## Control

Use cart acceleration $a$ as a virtual input. The angular equation becomes

$$
J\dot\omega=mgl\sin\theta-d\omega-ml a\cos\theta.
$$

For swing-up, the angular energy $E_p=J\omega^2/2+mgl\cos\theta$ satisfies $\dot E_p=-ml a\omega\cos\theta-d\omega^2$. Choose

$$
a=5(E_p-mgl)\omega\cos\theta-4x-3v.
$$

The energy term alone drives the energy error toward zero in the undamped case. Cart centering, damping and saturation modify that property. A short bounded startup acceleration breaks the exact downward equilibrium.

For local balance let $c=mgl/J$, $r=ml/J$, $h=d/J$. Set $a=k_xx+k_vv+k_\theta\theta+k_\omega\omega$ using the wrapped angle near upright. The closed-loop linear characteristic polynomial is

$$
(s^2-k_vs-k_x)(s^2+hs-c)+rs^2(k_\theta+k_\omega s).
$$

Matching the coefficients to $(s+2)(s+2.5)(s+3)(s+3.5)$ yields the gains in the implementation. Switching uses angle and angular-velocity thresholds with hysteresis. The local poles describe the unsaturated linearization, not global stability.

The actual force is computed from inverse dynamics:

$$
F=(M+m)a+ml\cos\theta\,\dot\omega-ml\sin\theta\,\omega^2+bv.
$$

Acceleration and force are saturated at 12 m/s² and the chosen force limit. The nonlinear plant is integrated by RK4 with zero-order-held force, normally at 5 ms. A rail violation stops the run at the first violating sample; there is no impact model or continuous-time rail certificate.

## Reproduction

- Default parameters: $M=1$ kg, $m=0.2$ kg, $L=0.7$ m, $g=9.81$ m/s², $b=0.04$ N·s/m, $d=0.001$ N·m·s/rad, force limit 20 N, rail bounds ±2.4 m.
- Node.js 18+ is required only for the numerical test and SVG generation.
- From this directory run: `node tests/test_model.js` and `node tools/make_preview.js`.
- A settled sample requires $|x|<0.02$ m, $|v|<0.05$ m/s, $|\mathrm{wrap}(\theta)|<0.02$ rad and $|\omega|<0.05$ rad/s. Success means the final trajectory remains within those tolerances for at least one second.

## Numerical results

| Scenario | First balance (s) | Final settling interval starts (s) | Peak travel (m) | Peak force (N) |
|---|---:|---:|---:|---:|
| Swing-up | 1.480 | 4.765 | 1.012 | 13.03 |
| Balance | 0.000 | 3.105 | 0.279 | 5.61 |
| Impulse recovery | 1.480 | 8.525 | 1.012 | 13.03 |
| Reflected perturbation | 2.585 | 3.290 | 0.653 | 15.04 |
| Step refinement | 1.480 | 4.737 | 1.010 | 13.05 |

All five scenarios passed the stated settling, sampled rail and force checks. Conservative RK4 energy drift over 10 seconds was 7.433e-10 J. These are deterministic numerical results for the listed model and settings, not a global guarantee.

## Matched fixed-base and cart-base experiment

The original acceleration/energy-shaping cart-pole above is preserved. This additional experiment uses the same single-input formulation as the two- and three-link studies. Both start from natural hanging rest and are planned to reach upright rest in 4 s, followed by 3 s of balance. See the [unified dynamics, assumptions and algorithms](../../shared/serial_pendulum/README.md).

![Computed synchronized nominal swing-up](serial-animation.svg)

| Nominal metric | Fixed base | Cart base |
| --- | ---: | ---: |
| Absolute actuator work (J) | 1.404 | 4.238 |
| Peak actuator input (approx.) | 0.278 N·m | 8.024 N |
| Peak cart travel (m) | — | 0.720 |

Both nominal rollouts and both rollouts with a 1 mN·m·s midpoint impulse passed the stated sampled acceptance criteria. The cart disturbance trial's maximum position and speed errors over its last half-second were approximately 0.00000165 and 0.00000358 in their respective coordinate units.

## Reproduction

From the repository root (Linux, Python 3.13):

```bash
python -m pip install -r shared/serial_pendulum/requirements.txt
export PYTHONPATH=shared OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
python -m serial_pendulum --order 1 --output /tmp/serial-1.html --json /tmp/serial-1.json
python -m serial_pendulum --order 1 --kick .001
python -m unittest discover -s studies/single-cart-pole/tests -p 'test_serial.py' -v
```

Open the exported HTML in a browser. Use `--base fixed` or `--base cart` for a single system, `--duration` and `--intervals` to replan, and `--open-loop` for the feedforward baseline. A nonzero exit code indicates a failed solve or audit.
