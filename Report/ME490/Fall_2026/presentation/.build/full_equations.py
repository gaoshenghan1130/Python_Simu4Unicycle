from pathlib import Path
import re,json,subprocess
import pypdfium2 as pdfium
base=Path('/Users/gaoshenghan/Desktop/Matlab_Simu4Unicycle')
out=base/'Report/ME490/Fall_2026/presentation/LaTeX_Equations/Full_Model';out.mkdir(exist_ok=True)
s=(base/'latex/Full_Unicycle_Model__Formula_Summary/main.tex').read_text()
blocks=re.findall(r'\\begin\{equation\}(.*?)\\end\{equation\}',s,re.S)
for i,b in enumerate(blocks[:20]):print(i,b[:65].replace('\n',' '))
items=[]
# exact equations from the project's formula summary, including all five n rows
for name,index in [('definitions',1),('structure',3),('inputs',4),('residual',5),('shorthand',6),('trig',7),('mass',8),('masscoeff',9),('n1',10),('n2',11),('n3',12),('n4',13),('n5',14),('kinematics',15)]:
 b=blocks[index].strip();tex=r'\documentclass[border=3pt]{standalone}\usepackage{amsmath,amssymb,newtxtext,newtxmath,xcolor}\setcounter{MaxMatrixCols}{20}\begin{document}\color[HTML]{333333}\fontsize{24}{29}\selectfont$\displaystyle '+b+r'$\end{document}'
 (out/(name+'.tex')).write_text(tex)
 p=subprocess.run(['xelatex','-interaction=nonstopmode','-halt-on-error',name+'.tex'],cwd=out,stdout=subprocess.PIPE)
 if p.returncode:raise RuntimeError(p.stdout.decode()[-1200:])
 d=pdfium.PdfDocument(str(out/(name+'.pdf')));page=d[0];w,h=page.get_size();page.render(scale=4).to_pil().save(out/(name+'.png'));items.append(dict(name=name,w=w,h=h,formula=b))
(out/'manifest.json').write_text(json.dumps(items))
