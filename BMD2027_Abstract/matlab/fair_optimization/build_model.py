"""Generate scalar C equations from the repository MATLAB model."""
from pathlib import Path
import re,subprocess
import sympy as sp
from scipy.io import loadmat
root=Path(__file__).resolve().parents[2];out=Path(__file__).resolve().parent
p=loadmat(root/'data/results.mat',simplify_cells=True)['result']['design']['p']
alias=['s1','s2','s3','sr','sg','psi','theta','phi','r','gamma','xG','yG']
src=['#include <math.h>','#include <stddef.h>', 'int model(const double*x,double F,double M2,double*dx){',
 'double M[25]={0},c[5]={0},dq[7]={0}; double F1=-F;']
src += [f'const double {key}={val:.17g};' for key,val in p.items()]
src += [f'const double {key}=x[{i}];' for i,key in enumerate(alias)]
for name in ['mass_matrix','model_residual','model_kinematics']:
 text=(root.parent/f'MATLAB/Full/model/{name}.m').read_text()
 text=re.sub(r'%[^\n]*','',text).replace('...\n','')
 for m in re.finditer(r'\b(M|c|dq)\((\d+)(?:,(\d+))?\)\s*=\s*([^;]+);',text):
  arr,i,j,expr=m.groups();index=(int(i)-1)*5+int(j)-1 if j else int(i)-1
  if re.fullmatch(r'M\(\d+,\d+\)',expr.strip()):
   a,b=map(int,re.findall(r'\d+',expr));cc=f'M[{(a-1)*5+b-1}]'
  else:cc=sp.ccode(sp.sympify(expr.replace('^','**'),locals={v:sp.Symbol(v) for v in alias}))
  src.append(f'{arr}[{index}]={cc};')
src += ['''
for(int i=0;i<5;i++)c[i]=-c[i];
for(int k=0;k<5;k++){
 int pivot=k;for(int i=k+1;i<5;i++)if(fabs(M[i*5+k])>fabs(M[pivot*5+k]))pivot=i;
 if(fabs(M[pivot*5+k])<1e-14)return 0;
 if(pivot!=k){for(int j=k;j<5;j++){double v=M[k*5+j];M[k*5+j]=M[pivot*5+j];M[pivot*5+j]=v;}double v=c[k];c[k]=c[pivot];c[pivot]=v;}
 for(int i=k+1;i<5;i++){double v=M[i*5+k]/M[k*5+k];for(int j=k+1;j<5;j++)M[i*5+j]-=v*M[k*5+j];c[i]-=v*c[k];}
}
for(int i=4;i>=0;i--){double v=c[i];for(int j=i+1;j<5;j++)v-=M[i*5+j]*dx[j];dx[i]=v/M[i*5+i];}
for(int i=0;i<7;i++)dx[5+i]=dq[i];return 1;
}
''']
(out/'nonlinear_model.c').write_text('\n'.join(src))
subprocess.run(['clang','-O3','-shared','-fPIC',str(out/'nonlinear_model.c'),str(out/'evaluate.c'),'-o',str(out/'model.so')],check=True)

if (out/'evaluate_nofeedforward.c').exists():
 subprocess.run(['clang','-O3','-shared','-fPIC',str(out/'nonlinear_model.c'),str(out/'evaluate_nofeedforward.c'),'-o',str(out/'model_nofeedforward.so')],check=True)
