# Inverted pendulum on a flexible tightrope

![Computed carriage travel and transverse cable motion](animation.svg)

A cable with distributed inertia supports a traversing trolley and a spherical
pendulum. The trolley drives along the material cable coordinate. Two
orthogonal pivot drives balance the pendulum and a passive attitude guide
carries the gimbal reaction. The guide constrains rotation while allowing
translation. Matched experiments compare fixed anchors, driven lead screws,
and the same screws combined with local cable-motion feedback.

[Open the interactive lab](web/index.html) · [Experiment measurements](results.json)

## Continuum equations

For material length coordinate \(X\), let \(r(X,t)\in\mathbb R^3\),
\(e=r_X/\|r_X\|\), \(\epsilon=\|r_X\|-1\), and \(\mu\) be the
constant material mass density. The axial tension in a Kelvin–Voigt
strand is \(N=EA\langle\epsilon\rangle_++c\epsilon_t\) in tension,
clipped at zero. The damping term is gated off in the slack phase.
The moving carriage has material location \(S(t)\) and center
\(R(t)=r(S(t),t)\). A point pendulum of length \(\ell\) has center \(R+\ell n\).

$$
\mu r_{tt}=(Ne)_X+\mu g-d\mu r_t-f_c\,\delta(X-S),\qquad
f_c=(m_t+m_b)(\ddot R-g)+m_b\ell\ddot n .
$$

Integrating through the moving force gives
\([Ne]-\mu\dot S^2[r_X]=f_c\) when the string is continuous and
the two traces of \(r_X\) can differ. This follows by differentiating
the continuity of \(r\) along \(S\), which implies
\([r_t]=-\dot S[r_X]\), and integrating the momentum equation.
At fixed or driven endpoints the positions follow the support kinematics.
End reactions can do work if and only if the endpoints move. The code
uses a smooth spatial load regularization of the singular contact.

If \(\varphi\) is the vector of gimbal angles and \(A=D_\varphi(\ell n)\),
the trolley and bob equations follow from the material kinetic energy

$$
T_c=\tfrac12m_t|\dot R|^2+\tfrac12m_b|\dot R+A\dot\varphi|^2,\qquad
\dot R=r_t+r_X\dot S,\qquad
\ddot R=r_{tt}+2r_{Xt}\dot S+r_{XX}\dot S^2+r_X\ddot S .
$$

A driven wheel produces generalized force \(u_S\) with power
\(u_S\dot S\), and the two pivot torques have power
\(u_\varphi^T\dot\varphi\). The potential sums gravitational potential
and \(EA\int\langle\epsilon\rangle_+^2/2\,dX\).
Along a smooth admissible motion the rate of total energy is wheel and
pivot power plus anchor-reaction power minus distributed and axial losses.
The spatially distributed wheel reaction and the support drive act on
the same cable degrees of freedom as the inertia terms.

## Discretization and feedback

Straight extensible elements with lumped endpoint masses retain changes
of length and direction without a small-slope expansion. A compact cubic
cardinal spline over four neighboring nodes describes the carriage's
effective contact footprint, yielding continuous shape derivatives
through the cell crossings. Its point Jacobian \(J=\partial R/\partial q\)
and the bob Jacobian \(J_b\) add the two positive semidefinite blocks
\(m_tJ^TJ\) and \(m_bJ_b^TJ_b\) to the cable mass matrix. They also apply
the reciprocal moving-mass forces \(J^Tm_t(g-b)\). This transpose rule
makes the discrete two-way coupling power-consistent.

The cable span is 5 m, with \(EA=2600\) N and \(\mu=0.27\) kg/m.
The loaded static sag is solved from force balance at the starting
trolley location. The actuation limits are 4 N in the material coordinate
and 2 N·m per pivot, with an additional tangent traction check against
0.52 times the normal load. Active screws lengthen the span at two
equal and opposite endpoints. The wave-aware controller uses the slope
coupling and local longitudinal material velocity in addition to position
and velocity feedback. A lateral midspan impulse excites the 3D cable.

## Measurements and validity

The paired 22- and 44-element studies compare final location, cable
load, tension, strain, and work. The independent time-integrator audit
also reports the difference in carriage location. The minimum tension
gives a characteristic transverse wave speed \(\sqrt{N/\mu}\) of the
local continuum linearization around a stretched straight segment.
Finite deformed, moving-carriage runs provide the load and wave
measurements. The carriage grip and antirotation guide remain dedicated
passive constraints. Peak wave-induced force is mesh-sensitive and is
reported alongside the terminal tracking error.

## Run the lab

From this study directory on Linux with Python 3.11 or newer:

~~~sh
python -m pip install -r requirements.txt
OPENBLAS_NUM_THREADS=1 python tools/make_artifacts.py
OPENBLAS_NUM_THREADS=1 python -m unittest discover -s tests -v
OPENBLAS_NUM_THREADS=1 python server.py --port 8000
~~~

The local server supports independent disturbance and integration-step
changes. The line colors in the scene encode the computed cable tension.
