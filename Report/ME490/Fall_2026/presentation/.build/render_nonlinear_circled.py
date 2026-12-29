from pathlib import Path
import subprocess,pypdfium2 as pdfium
p=Path('Report/ME490/Fall_2026/presentation/LaTeX_Equations/Nonlinear_Forms').resolve()
f=r'\begin{aligned}\mathcal D\dot\sigma_3={}&-J_{W1}V_0\dot\theta-2m_rr\sigma_3\dot r\\&+\sigma_3\big[Rm_rr(1+\sec^2\theta)\\&\qquad+(\hat c+m_rr^2)\tan\theta\big]\dot\theta,\\\mathcal D={}&c+m_rr^2-Rm_rr\tan\theta.\end{aligned}'
(p/'nonlinear_yaw.tex').write_text(r'\documentclass[border=3pt]{standalone}\usepackage{amsmath,amssymb,newtxtext,newtxmath,xcolor}\begin{document}\color[HTML]{333333}\fontsize{24}{30}\selectfont$\displaystyle '+f+r'$\end{document}')
r=subprocess.run(['xelatex','-interaction=nonstopmode','-halt-on-error','nonlinear_yaw.tex'],cwd=p,stdout=subprocess.PIPE);assert r.returncode==0
pdf=pdfium.PdfDocument(str(p/'nonlinear_yaw.pdf'));pdf[0].render(scale=3).to_pil().save(p/'nonlinear_yaw.png')
