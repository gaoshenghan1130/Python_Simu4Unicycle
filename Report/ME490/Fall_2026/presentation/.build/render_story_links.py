from pathlib import Path
import subprocess,pypdfium2 as pdfium
root=Path('Report/ME490/Fall_2026/presentation/LaTeX_Equations/Story_Links').resolve();root.mkdir(exist_ok=True)
items={
'residual':r'\mathcal R(x_b,\dot{\boldsymbol\sigma},u)=M(x_b)\dot{\boldsymbol\sigma}+c(x_b,u)=0',
'variation':r'\begin{aligned}\dot{\boldsymbol\sigma}_e=0\quad\Longrightarrow\quad M_e\,\delta\dot{\boldsymbol\sigma}+C_x\,\delta x_b+C_u\,\delta u&=0,\\ C_x=\left.\frac{\partial c}{\partial x_b}\right|_e,\qquad C_u=\left.\frac{\partial c}{\partial u}\right|_e.&\end{aligned}',
'jacobian':r'\delta\dot x_b=A\,\delta x_b+B\,\delta u,\qquad A=\left.\frac{\partial f_b}{\partial x_b}\right|_e,\quad B=\left.\frac{\partial f_b}{\partial u}\right|_e',
'compatibility':r'\dot C=w^{\mathsf T}(A_\ell y_\ell+B_\ell F)=0\quad\Longrightarrow\quad w^{\mathsf T}y_e=C_0',
}
for name,formula in items.items():
 (root/(name+'.tex')).write_text(r'\documentclass[border=3pt]{standalone}\usepackage{amsmath,amssymb,newtxtext,newtxmath,xcolor}\begin{document}\color[HTML]{333333}\fontsize{24}{30}\selectfont$\displaystyle '+formula+r'$\end{document}')
 proc=subprocess.run(['xelatex','-interaction=nonstopmode','-halt-on-error',name+'.tex'],cwd=root,stdout=subprocess.PIPE,stderr=subprocess.STDOUT)
 if proc.returncode:raise RuntimeError(proc.stdout.decode()[-1200:])
 pdfium.PdfDocument(str(root/(name+'.pdf')))[0].render(scale=2.5).to_pil().save(root/(name+'.png'))
