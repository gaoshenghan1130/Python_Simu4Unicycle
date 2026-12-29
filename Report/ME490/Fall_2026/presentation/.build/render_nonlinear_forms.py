from pathlib import Path
import subprocess,pypdfium2 as pdfium
out=Path('Report/ME490/Fall_2026/presentation/LaTeX_Equations/Nonlinear_Forms').resolve();out.mkdir(exist_ok=True)
forms={
'goal':r'I(\theta,r,\sigma_3;V_0)=C_I,\qquad \dot I=0\ \text{would mean exact conservation}',
'product':r'\boxed{I_\sigma=\frac{\sigma_3}{c}\big[(c+m_rr^2)\cos\theta-Rm_rr\sin\theta\big]+\kappa\sin\theta}',
'product_residual':r'\dot I_\sigma=\frac{\sigma_3}{c}\!\left[\big(Rm_rr\sec\theta+(\hat c-c)\sin\theta\big)\dot\theta-Rm_r\sin\theta\,\dot r\right]',
'firstorder':r'I_\sigma,\ I_\theta,\ I_r=\sigma_3+\kappa\theta+\text{higher-order terms}',
'sigma':r'I_\sigma=\frac{\sigma_3}{c}\big[(c+m_rr^2)\cos\theta-Rm_rr\sin\theta\big]+\kappa\sin\theta',
'theta':r'I_\theta=\mu(\theta,r)\sigma_3+\int_0^\theta\mu(u,r)q(u,r)\,du',
'rod':r'I_r=\frac{\sigma_3}{c}(c+m_rr^2)\cos\theta+\kappa\sin\theta=I_\sigma+\frac{Rm_rr\sigma_3\sin\theta}{c}',
'coeffs':r'\begin{aligned}\mathcal D&=c+m_rr^2-Rm_rr\tan\theta,\\p(\theta,r)&=\frac{Rm_rr(1+\sec^2\theta)+(\hat c+m_rr^2)\tan\theta}{\mathcal D},\quad q(\theta,r)=\frac{J_{W1}V_0}{\mathcal D},\\\mu(\theta,r)&=\exp\!\left[-\int_0^\theta p(u,r)\,du\right].\end{aligned}',
'theta_residual':r'\dot I_\theta=\left[\frac{\partial I_\theta}{\partial r}-\frac{2m_rr\sigma_3\mu}{\mathcal D}\right]\dot r',
'constants':r'c=J_{Pz}+J_R+J_{W2},\quad\hat c=c-J_{W1}-(J_{Py}+J_{Pz}-J_{Px}),\quad\kappa=J_{W1}V_0/c',
'weighted':r'I_w=w_\sigma I_\sigma+w_\theta I_\theta+w_rI_r,\qquad w_\sigma+w_\theta+w_r=1',
'midpoint':r'I_{\rm mid}=\tfrac12 I_\sigma+\tfrac12 I_r',
'weights':r'(w_\sigma,w_\theta,w_r)=(0.746066041172,\ -0.177218777588,\ 0.431152736416)',
'eval':r'e_I(t)=I(x(t);V_0)-I(x(0);V_0),\qquad R_I(t)=\nabla_xI\cdot f_{\rm full}',
'mu_forms':r'\begin{aligned}\alpha&=\hat c/c,\quad \mu_0(\theta)=\cos^\alpha\theta,\quad J_0(\theta)=\int_0^\theta\cos^\alpha u\,du,\\I_\mu&=\sigma_3\mu_0+\kappa J_0,\\I_{\mu r}&=\left(1+\frac{m_rr^2}{c}\right)\sigma_3\mu_0+\kappa J_0,\\I_{\rm cubic}&=\sigma_3+\kappa\theta+\frac{m_r}{c}r^2\sigma_3-\frac{\alpha}{2}\theta^2\sigma_3-\frac{\kappa\alpha}{6}\theta^3.\end{aligned}',
'mixes':r'\begin{aligned}C_r^{\rm corr}&=\frac{Rm_rr\sigma_3\sin\theta}{c},\quad I_\lambda=I_\sigma+\lambda C_r^{\rm corr},\\I_{\rm adaptive}&=I_\sigma+\big[\lambda+(1-\lambda)\sin^4\theta\big]C_r^{\rm corr},\\I_{\lambda,\beta}&=I_\sigma+\lambda C_r^{\rm corr}+\kappa\beta\sin^3\theta.\end{aligned}',
'speed':r'\begin{aligned}V_{\rm actual}&=\sigma_2-\sigma_3\tan\theta,\qquad \Delta V=V_{\rm actual}-V_0,\\\widetilde\sigma_3&=\sigma_3-\frac{Rm_rr}{\mathcal D(\theta,r)}\Delta V,\\I_j^{V}(\theta,r,\sigma_3,V_{\rm actual})&=I_j(\theta,r,\widetilde\sigma_3;V_0),\qquad j\in\{\sigma,\theta,r\},\\I_w^{V}&=w_\sigma I_\sigma^{V}+w_\theta I_\theta^{V}+w_rI_r^{V}.\end{aligned}'
}
for name,formula in forms.items():
 (out/(name+'.tex')).write_text(r'\documentclass[border=3pt]{standalone}\usepackage{amsmath,amssymb,newtxtext,newtxmath,xcolor}\begin{document}\color[HTML]{333333}\fontsize{24}{30}\selectfont$\displaystyle '+formula+r'$\end{document}')
 r=subprocess.run(['xelatex','-interaction=nonstopmode','-halt-on-error',name+'.tex'],cwd=out,stdout=subprocess.PIPE,stderr=subprocess.STDOUT)
 if r.returncode:raise RuntimeError(r.stdout.decode()[-2000:])
 d=pdfium.PdfDocument(str(out/(name+'.pdf')));d[0].render(scale=3).to_pil().save(out/(name+'.png'))
print('Rendered',len(forms),'equations')
