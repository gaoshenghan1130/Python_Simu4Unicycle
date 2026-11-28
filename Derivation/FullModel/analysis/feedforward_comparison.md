# Nonlinear equilibrium feedforward

Assume $B_P=0$, fixed wheel angular speed $V$, and
$\Omega=\sigma_3/\cos\theta$. Let $\mathcal R(\theta,\Omega)$ be the
small-displacement root of the full nonlinear equilibrium-sheet equation.
The force expression is

\[
\mathcal F(\theta,\Omega,r)=m_r\left[
R(V+\Omega\sin\theta)\Omega\cos\theta+g\sin\theta-r\Omega^2\cos^2\theta\right].
\]

\[
F=F_{\rm ff}-\ell_1\sigma_1-\ell_2\sigma_r
-\ell_3(r-r_{\rm des})-\eta\ell_4(\theta-\theta_e).
\]

Choose force and rod references independently:

\[
F_{\rm ff}=\mathcal F(\theta_e,\Omega_e,r_e)
\quad\text{or}\quad\mathcal F(\theta,\Omega,r),\qquad
r_{\rm des}=r_e\quad\text{or}\quad\mathcal R(\theta,\Omega).
\]

Here $\sigma_{3e}=C_0-\kappa\theta_e$,
$\Omega_e=\sigma_{3e}/\cos\theta_e$, and
$r_e=\mathcal R(\theta_e,\Omega_e)$. The invariant plane selects the target;
it is not assumed to be an exact invariant of the full nonlinear model.
Current-state force uses actual rod position; the rod reference uses the
equilibrium root. The longitudinal controller remains unchanged.

![Nonlinear fixed versus current-state force FF](figures/feedforward_fixed_vs_state.png)

```matlab
% Run studies/plot_state_ff_controller.m, editing these options at its top:
force_reference = 'state';       % 'fixed' or 'state'
rod_reference = 'fixed';         % 'fixed' or 'state'
equilibrium_model = 'nonlinear'; % 'linear' reproduces the old equations
```

Default: nonlinear current-state force with a fixed nonlinear rod target,
20 s, all initial states zero except theta and phi_dot. Existing gain #3024
is retained; it was tuned for the previous linear-reference law.
At theta0=1.5 deg the nonlinear default completes 20 s with peak lean
5.1361 deg. With rod_reference='state', the same gain hits the 0.4 m rod
stop at approximately 0.698 s; that feedback variant needs gain redesign.
The nonlinear expressions use Omega=sigma3/cos(theta) regardless of the
legacy linear-only current_rate option. Historical scans require
`equilibrium_model='linear'` for exact replay.
