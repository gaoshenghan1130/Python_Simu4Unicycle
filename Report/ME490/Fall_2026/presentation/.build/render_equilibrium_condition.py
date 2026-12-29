from pathlib import Path
import subprocess,pypdfium2 as pdfium
root=Path('Report/ME490/Fall_2026/presentation/LaTeX_Equations/Research_Story').resolve()
items={
'full_equilibrium_rates':r'\boldsymbol\sigma_e=\begin{bmatrix}0&V+\Omega\sin\theta&\Omega\cos\theta&0&\Omega\sin\theta\end{bmatrix}^{T},\qquad M_{2e}=B_PV',
'full_equilibrium_constraint':r'\begin{aligned}\mathcal E(\theta,\Omega,r)={}&-G_T\sin\theta+gm_r r\cos\theta\\&-V\Omega\bigl(H\cos\theta+Rm_r r\sin\theta\bigr)\\&+\Omega^2\bigl[(K_T+m_r r^2)\sin\theta\cos\theta+Rm_r r\cos(2\theta)\bigr]=0\end{aligned}',
'full_equilibrium_coefficients':r'\begin{aligned}G_T&=g[R(m_p+m_w+m_r)+hm_p],\quad H=J_{W1}+R^2(m_p+m_w+m_r)+Rm_ph,\\K_T&=c-J_{Py}-m_ph^2-Rm_ph-H,\qquad c=J_{Pz}+J_R+J_{W2}.\end{aligned}'
}
for name,formula in items.items():
 (root/(name+'.tex')).write_text(r'\documentclass[border=3pt]{standalone}\usepackage{amsmath,amssymb,newtxtext,newtxmath,xcolor}\begin{document}\color[HTML]{333333}\fontsize{24}{29}\selectfont$\displaystyle '+formula+r'$\end{document}')
 proc=subprocess.run(['xelatex','-interaction=nonstopmode','-halt-on-error',name+'.tex'],cwd=root,stdout=subprocess.PIPE,stderr=subprocess.STDOUT)
 if proc.returncode:raise RuntimeError(proc.stdout.decode()[-2000:])
 pdf=pdfium.PdfDocument(str(root/(name+'.pdf')));pdf[0].render(scale=3).to_pil().save(root/(name+'.png'))
print('Rendered 3 equations')
