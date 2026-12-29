from pathlib import Path
import subprocess,pypdfium2 as pdfium
root=Path('Report/ME490/Fall_2026/presentation/LaTeX_Equations/Invariant_Story').resolve();root.mkdir(exist_ok=True)
items={
'full_rows':r'''\begin{aligned}M_{11}\dot\sigma_1+M_{13}\dot\sigma_3+n_1&=RF-B_RR(R\sigma_1+\sigma_r),\\M_{22}\dot\sigma_2-Rm_rr\dot\sigma_3+bc_\gamma\dot\sigma_g+n_2&=M_2-B_P(\sigma_2-\sigma_g),\\\color[HTML]{4D1434}M_{13}\dot\sigma_1-Rm_rr\dot\sigma_2+M_{33}\dot\sigma_3+n_3&\color[HTML]{4D1434}=0,\\m_r\dot\sigma_r+n_4&=F-B_R(R\sigma_1+\sigma_r),\\bc_\gamma\dot\sigma_2+I_g\dot\sigma_g+n_5&=-M_2+B_P(\sigma_2-\sigma_g),\\[5pt]\dot\psi&=\sigma_3/\cos\theta,\\\dot\theta&=\sigma_1,\\\dot\phi&=\sigma_2-\sigma_3\tan\theta,\\\dot r&=R\sigma_1+\sigma_r,\\\dot\gamma&=\sigma_g-\sigma_3\tan\theta,\\\dot x_G&=R\sigma_1\sin\psi\cos\theta+R\sigma_2\cos\psi,\\\dot y_G&=-R\sigma_1\cos\psi\cos\theta+R\sigma_2\sin\psi.\end{aligned}''',
'yaw_nonlinear':r'M_{13}\dot\sigma_1-Rm_rr\dot\sigma_2+M_{33}\dot\sigma_3+n_3=0',
'yaw_linear':r'\begin{aligned}c\,\delta\dot\sigma_3+J_{W1}V\,\delta\sigma_1&=0,\\\delta\dot\theta&=\delta\sigma_1,\qquad\kappa=\frac{J_{W1}V}{c}.\end{aligned}',
'derivative':r'\frac{d}{dt}\bigl(\delta\sigma_3+\kappa\,\delta\theta\bigr)=0',
'invariant':r'\boxed{\sigma_3+\kappa\theta=C_0}',
'level':r'\mathcal P_{C_0}=\{y:w^Ty=C_0\},\qquad C_0=w^Ty(0)',
'states':r'y=\begin{bmatrix}\sigma_1&\sigma_r&r&\theta&\sigma_3\end{bmatrix}^{T},\quad w=\begin{bmatrix}0&0&0&\kappa&1\end{bmatrix}^{T}',
'null':r'w^TA=0,\quad w^TB=0,\quad \operatorname{rank}\!\begin{bmatrix}B&AB&\cdots&A^4B\end{bmatrix}=4',
'reduction':r'\begin{aligned}\operatorname{im}T&=\ker(w^T),\quad T^TT=I_4,\\e&=y-y_e=Tz,\qquad z=T^T(y-y_e)\in\mathbb R^4,\\\dot z&=\underbrace{T^TAT}_{A_c}z+\underbrace{T^TB}_{B_c}(F-F_e).\end{aligned}',
'compatible':r'\begin{aligned}w^Ty_e&=w^Ty(0)=C_0,\\\sigma_{3e}&=C_0-\kappa\theta_e,\\r_e&=\frac{G_T\theta_e+HV\sigma_{3e}}{gm_r},\\F&=F_e-Kz.\end{aligned}'
}
for name,formula in items.items():
 (root/(name+'.tex')).write_text(r'\documentclass[border=3pt]{standalone}\usepackage{amsmath,amssymb,newtxtext,newtxmath,xcolor}\begin{document}\color[HTML]{333333}\fontsize{24}{30}\selectfont$\displaystyle '+formula+r'$\end{document}')
 proc=subprocess.run(['xelatex','-interaction=nonstopmode','-halt-on-error',name+'.tex'],cwd=root,stdout=subprocess.PIPE,stderr=subprocess.STDOUT)
 if proc.returncode:raise RuntimeError(proc.stdout.decode()[-1500:])
 p=pdfium.PdfDocument(str(root/(name+'.pdf')));p[0].render(scale=3).to_pil().save(root/(name+'.png'))
print('Rendered',len(items),'equations')
