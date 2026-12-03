# Granular-material-filled inverted pendulum

![Computed particle positions and container motion](animation.svg)

A driven rigid shell contains mobile discs. The shell swings from hanging
to upright while the bed can migrate, dilate, and collide with the cap.
The same controller family is evaluated on an empty shell, a fixed
matched payload, a compressible particle fluid, and several granular beds.

[Open the interactive lab](web/index.html) · [Load, energy and parameter scans](results.json)

## Container and discrete elements

The cavity is 0.25 m wide and extends from 0.20 to 0.86 m along the
shell. A fixed pivot imposes translation at its bearing while allowing
rotation. \(R(\theta)\) maps material coordinates to world coordinates
and \(J\) is the generator for positive clockwise rotation. Particle
positions, velocities and spin rates are integrated in world coordinates.
The disc inertia is \(I_i=m_i a_i^2/2\).

For a pair with gap \(d-a_i-a_j\), the overlap is
\(\delta=(a_i+a_j-d)_+\). A common contact point on the centerline
defines both contact lever arms \(r_i,r_j\). Contact speed
\(w=(v_i+\omega_i Jr_i)-(v_j+\omega_j Jr_j)\) is projected onto
normal \(n\) and tangent \(Jn\). For a closed contact,

$$
f_n=\max(0,k\delta-c_n w_n),\qquad
f_t=\operatorname{clip}(-c_tw_t,-\mu f_n,\mu f_n),\qquad
F=f_n n+f_t Jn .
$$

Normal damping is initialized from the linear oscillator restitution
relation using reduced mass. The effective rebound after clipping the
tensile branch must be interpreted as a simulation output. At walls the
other contact velocity is the shell velocity at the same spatial
contact point. Each pair applies opposite forces to the participants
and torques via work-conjugate levers. The equations are

$$
m_i\dot v_i=m_i g+\sum_jF_{ij},\quad
I_i\dot\omega_i=\sum_j(Jr_{ij})^TF_{ij},\quad
I_s\ddot\theta=u+m_sg_0s_s\sin\theta-b\dot\theta
                   -\sum_{\rm wall}(Jp_c)^TF_{\rm wall}.
$$

The common force application point also pairs internal angular impulses
exactly. About the fixed pivot, instantaneous angular momentum change
equals gravity, drive and bearing torque. Total energy consists of
shell and mobile-payload gravitational, translational, rotational and
normal contact elastic terms. Each closed contact loses power
\((k\delta-f_n)w_n-f_tw_t\). Its nonnegativity follows from
the dashpot sign and the clamp. The shell balance adds motor work and
bearing heat. The experiment reports their integrated defect.

The mass center and instantaneous rigidly locked inertia are
\(c=M^{-1}\sum_i m_i p_i\) and
\(I_{\rm locked}=I_s+\sum_i(m_i|p_i|^2+I_i)\). The actual momentum also
includes relative particle motion. Consequently a time-dependent
inertia alone is insufficient to reconstruct the instantaneous load.

## Comparator, control and convergence

The liquid comparator uses a compact-support pressure-energy model.
For kernel \(W(q)=(1-q)^4(1+4q)\) on \(0\le q\le1\),
\(\rho_i=\sum_jm_jW(|p_i-p_j|/h)\) and particle compressional energy is
\(\tfrac12K\sum_i m_i\langle\rho_i/\rho_0-1\rangle_+^2\).
The pressure force is the negative exact position gradient. Pairwise
viscosity dissipates the normal and tangential relative velocities.
The comparator uses the same mass and cavity as the 28-disc bed. This is
a planar compressible particle approximation with penalty wall boundaries.

The controller uses a frozen effective inertia and first moment in the
feed-forward terms, plus measured angle and angular-rate feedback. The
input is capped at 7.5 N·m. A shaped variant perturbs the mid-stroke
reference to alter bed migration and torque demand. The baseline and
shaped cases share the deadline and payload. The simulation checks
shell capture, payload wall torque, bed travel, peak contacts and
collision heat. Single-variable sweeps vary particle count, restitution,
static friction bound and deterministic radius dispersion. The two
independent numerical methods follow full particle degrees of freedom.
The results record differences in work, heat and terminal angle under
time refinement, with a 72-disc comparator at matched bulk fill and smaller
disc size. Particle-level microscopic trajectories can diverge
through changes in collision order.

The soft-contact law follows the discrete-element approach.
[Cundall and Strack, 1979](https://doi.org/10.1680/geot.1979.29.1.47)

## Run the lab

From this study directory on Linux with Python 3.11 or newer:

~~~sh
python -m pip install -r requirements.txt
OPENBLAS_NUM_THREADS=1 python tools/make_artifacts.py
OPENBLAS_NUM_THREADS=1 python -m unittest discover -s tests -v
OPENBLAS_NUM_THREADS=1 python server.py --port 8000
~~~

The lab plots accumulated motor work and dissipated contact energy,
and displays the active particle-particle contacts and the moving
payload center.
