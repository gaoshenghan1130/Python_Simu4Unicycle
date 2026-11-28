# Continuous intersection feedback with separated gains

Assume \(B_p=0\). The force uses curve feedback; torque retains the independent longitudinal LQR.
The original yellow plane and blue equilibrium surface define the fixed curve

\[
\sigma_{3c}(q)=C_0-\kappa q,\quad
\Omega_c(q)=\frac{C_0-\kappa q}{\cos q},\quad
r_c(q)=\frac{-2c(q)}{b(q)+\sqrt{b(q)^2-4a(q)c(q)}},\quad q=\theta,
\]

\[
\begin{aligned}
a(q)&=m_r\Omega_c^2\sin q\cos q,\\
b(q)&=gm_r\cos q-VRm_r\Omega_c\sin q+Rm_r\Omega_c^2\cos(2q),\\
c(q)&=-G_T\sin q-VH\Omega_c\cos q+K_T\Omega_c^2\sin q\cos q,
\end{aligned}
\]

\[
\begin{gathered}
C_0=\sigma_3(0)+\kappa\theta(0),\qquad
\kappa=\frac{J_{W1}V}{J_{Pz}+J_R+J_{W2}},\\
G_\ell=g[R(m_p+m_w)+hm_p],\quad L=J_{W1}+R^2(m_p+m_w)+Rhm_p,\\
G_T=G_\ell+Rm_rg,\quad H=L+R^2m_r,\\
K_T=J_{Pz}+J_R+J_{W2}-J_{Py}-m_ph^2-Rm_ph-H.
\end{gathered}
\]

**Curve capture.** Define seven normal errors and two sliding variables:

\[
e_c=\begin{bmatrix}
\sigma_1\\\sigma_r\\r-r_c(\theta)\\\sigma_3+\kappa\theta-C_0\\
\dot\phi-V\\\dot\gamma\\\gamma
\end{bmatrix},\qquad s_c=C_s e_c.
\]

**Simultaneous weak point feedback.** Select the point $\theta_*=0$ on the
same curve. Then

\[
\sigma_{3*}=C_0,\qquad r_* = \frac{HVC_0}{m_r(g+RC_0^2)}.
\]

Let $\chi=[\sigma_1,\sigma_2,\sigma_3,\sigma_r,\sigma_g,\theta,r,\gamma]^T$
and $s_p=C_p(\chi-\chi_*)$. Apply the direct feedback

\[
\boxed{
\begin{aligned}
F&=F_c(\theta)-k_n(C_s)_{1,:}e_c-k_t(C_p)_{1,:}(\chi-\chi_*),\\
M_2&=-K_l[\dot\phi-V,\ \dot\gamma,\ \gamma]^T,\qquad k_n=20,\quad k_t=1.
\end{aligned}
}
\]

In particular,

\[
\boxed{F=F_c(\theta)-20(C_s)_{1,:}e_c-(C_p)_{1,:}(\chi-\chi_*).}
\]

The current-curve feedforward is

\[
F_c(\theta)=m_r\left[
R(V+\Omega_c\sin\theta)\Omega_c\cos\theta
+g\sin\theta-r_c\Omega_c^2\cos^2\theta\right].
\]

Both feedback terms act from the start. There is no state-dependent input
inversion, boundary-layer term, stage switching, pitch reference, or amplitude search.
$C_s$ is the fixed scan-tuned matrix from centered-rod candidate #1718; $C_p$ retains
the normalized LQR-based point-error design. Full-precision default gains
are stored in `MATLAB/Full/config/tuned_controller_gains.m`. The weak point term is not an independently
actuated tangent direction. Force and torque are limited to 27.5 N and 15 N m.

Only the force rows of the previous curve/point gains are applied. The torque uses
`Q_long=[1 1 5]`, `rho_long=0.1`, as in the balancing controller.
The previous joint-input scan results do not validate the separated controller.
With centered initial rod $r(0)=0$, initial lean $1.5^\circ$, and initial
yaw rate 0.05 rad/s, the centered-rod gain scan reduces theta overshoot from 5.041 to 4.407 deg.
The new default simulation completes 20 s without saturation, reaching
approximately $\theta=1.5212^\circ$ at 20 s. It does not reach the requested zero-lean point.
The yellow plane is a linear invariant, not an established exact invariant of the full nonlinear model.

Purple: trajectory. Teal: fixed blue/yellow intersection. Yellow diamond:
selected point. Dotted lines in the state histories show the requested target.

![Continuous intersection feedback](figures/intersection_sliding.png)

![Full-model state histories](figures/intersection_sliding_states.png)

```matlab
cd('/Users/gaoshenghan/Desktop/Matlab_Simu4Unicycle/MATLAB/Full');
study = run_study('intersection_manifold');
% Equivalent entry: run_study('intersection_sliding')
study = run_study('intersection_manifold',struct( ...
    'normal_gain',20,'tangent_gain',1,'target_theta_deg',0, ...
    'theta0_deg',1.5,'duration',20));
% Recompute the original LQR-derived curve gain:
study = run_study('intersection_manifold',struct('curve_gain',[]));
% Curve feedback alone:
study = run_study('intersection_manifold',struct('tangent_gain',0));
```
