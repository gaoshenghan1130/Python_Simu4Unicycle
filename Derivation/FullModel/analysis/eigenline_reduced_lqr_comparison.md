# Eigenline versus reduced-model LQR: a shared target

Assume \(B_p=0\), with nominal wheel angular speed \(V\). Both controllers use
\(y=[\sigma_1,\sigma_r,r,\theta,\sigma_3]^T\) and the same reduced-model reference

\[
y_e=\begin{bmatrix}0&0&r_e&\theta_e&\Omega_e\end{bmatrix}^T,\qquad
\theta_e=0,\qquad \Omega_e=C_0-\kappa\theta_e,
\]

\[
C_0=\sigma_3(0)+\kappa\theta(0),\quad
\kappa=\frac{J_{W1}V}{J_{Pz}+J_R+J_{W2}},\quad
\eta=\sqrt{1+\kappa^2},\quad
r_e=\frac{G_T\theta_e+HV\Omega_e}{gm_r}.
\]

**Eigenline controller (red).** Translate the target line to
\(y_e+\operatorname{span}(v_0)\), where \(v_0=[0,0,c_r,c_\theta,1]^T\).
Its intersection with the initial linear invariant plane is the shared point \(y_e\).
With \(\Delta\sigma_3=\sigma_3-\Omega_e\),

\[
\boxed{\begin{aligned}
F_{\mathrm{eig}}={}&m_r(g\theta+RV\sigma_3)-k_1\sigma_1-k_2\sigma_r\\
&-k_3\left[r-r_e-c_r\Delta\sigma_3\right]
-k_4\left[\theta-\theta_e-c_\theta\Delta\sigma_3\right],
\end{aligned}}
\]

\[
c_r=\frac{V(gL-RG_\ell)}{g^2m_r},\qquad c_\theta=-\frac{RV}{g}.
\]

**Reduced balancing LQR (blue).** Using the same \((r_e,\theta_e,\Omega_e)\),

\[
\boxed{\begin{aligned}
F_{\mathrm{bal}}={}&m_r(g\theta_e+RV\Omega_e)
-\ell_1\sigma_1-\ell_2\sigma_r\\
&-\ell_3\left[r-\frac{G_T\theta_e+HV\Omega_e}{gm_r}\right]
-\eta\ell_4(\theta-\theta_e).
\end{aligned}}
\]

The constants are

\[
\begin{gathered}
G_\ell=g[R(m_p+m_w)+hm_p],\quad L=J_{W1}+R^2(m_p+m_w)+Rhm_p,\\
G_T=G_\ell+Rm_rg,\qquad H=L+R^2m_r.
\end{gathered}
\]

Only the LQR gains \(k_i\) and \(\ell_i\) are left symbolic.
Both controllers use the same longitudinal feedback
\(M_2=-K_l[\dot\phi-V,\dot\gamma,\gamma]^T\).
The figure applies these reduced-model force laws to the same full nonlinear
plant at \(RV=1.2\,\mathrm{m/s}\). The diamond marks their shared reduced-model
target; nonlinear terminal offsets may differ.

![Two reduced-model controllers with a shared target](figures/eigenline_reduced_lqr_comparison.png)

The command below opens the state-space comparison and a second figure overlaying
all 12 state histories, both inputs, forward speed, and invariant drift.

```matlab
cd('/Users/gaoshenghan/Desktop/Matlab_Simu4Unicycle/MATLAB/Full');
study = run_study('eigenline_reduced_comparison');
```
