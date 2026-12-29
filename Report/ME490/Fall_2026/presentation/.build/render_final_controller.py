from pathlib import Path
import subprocess,pypdfium2 as pdfium
p=Path('Report/ME490/Fall_2026/presentation/LaTeX_Equations/Final_Controller').resolve();p.mkdir(exist_ok=True)
fs={
'force':r'\boxed{F=F_{\rm ff}(\theta,\Omega,r)-\ell_1\sigma_1-\ell_2\sigma_r-\ell_3(r-r_{\rm ref})-\ell_4\eta(\theta-\theta_e)}',
'feedforward':r'F_{\rm ff}=m_r\!\left[R(V_0+\Omega\sin\theta)\Omega\cos\theta+g\sin\theta-r\Omega^2\cos^2\theta\right],\quad\Omega=\frac{\sigma_3}{\cos\theta}',
'reference':r'\mathcal E(\theta,\Omega,r_{\rm ref})=0,\qquad \theta_e=0,\qquad \eta=\sqrt{1+\kappa^2}',
'longitudinal':r'M_2=B_PV_0-K_{\rm lon}\begin{bmatrix}\dot\phi-V_0&\dot\gamma&\gamma\end{bmatrix}^{T}'
}
for n,f in fs.items():
 (p/(n+'.tex')).write_text(r'\documentclass[border=3pt]{standalone}\usepackage{amsmath,amssymb,newtxtext,newtxmath,xcolor}\begin{document}\color[HTML]{333333}\fontsize{24}{30}\selectfont$\displaystyle '+f+r'$\end{document}')
 r=subprocess.run(['xelatex','-interaction=nonstopmode','-halt-on-error',n+'.tex'],cwd=p,stdout=subprocess.PIPE);assert r.returncode==0
 pdf=pdfium.PdfDocument(str(p/(n+'.pdf')));pdf[0].render(scale=3).to_pil().save(p/(n+'.png'))
