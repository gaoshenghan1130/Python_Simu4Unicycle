"""Nonlinear fixed-target trial. Directly translates the repository model's
scalar MATLAB assignments; checks linearization and replays the saved baseline.
Run from any directory. Requires numpy, scipy, matplotlib.
"""
from pathlib import Path
import re,json
import numpy as np
from numpy import sin,cos,tan
from scipy.io import loadmat,savemat
from scipy.integrate import solve_ivp
from scipy.linalg import solve_continuous_are
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
folder=Path(__file__).resolve().parents[1];repo=folder.parent
r=loadmat(folder/'data/results.mat',simplify_cells=True)['result'];d=r['design'];p=d['p']
idx=d['idx'].astype(int)-1;xe=r['xe'];x0=r['initial_state'];eta=d['eta']
# These model files contain only scalar assignments and standard trig functions.
def translate(name,args,out):
 text=(repo/f'MATLAB/Full/model/{name}.m').read_text()
 text=re.sub(r'%[^\n]*','',text).replace('...\n','')
 lines=[]
 for statement in text.split(';'):
  z=statement.strip()
  if not z:continue
  z=re.sub(r'^function[^\n]*\n','',z).strip()
  if z=='end' or '=x(:)' in z.replace(' ','') or '=u(:)' in z.replace(' ',''):continue
  z=z.replace('^','**')
  z=re.sub(r'p\.(\w+)',r"p['\1']",z)
  z=re.sub(r'zeros\((\d+),(\d+)\)',lambda m:'np.zeros(('+m[1]+','+m[2]+'),dtype=x.dtype)' if m[2]!='1' else 'np.zeros('+m[1]+',dtype=x.dtype)',z)
  z=re.sub(r'\b(M|c|dq|x|u)\((\d+)(?:,(\d+))?\)',lambda m:m[1]+'['+str(int(m[2])-1)+((', '+str(int(m[3])-1)) if m[3] else '')+']',z)
  lines.append(' '+z)
 source='def '+name+'('+args+'):\n'+'\n'.join(lines)+'\n return '+out+'\n'
 ns=dict(np=np,sin=sin,cos=cos,tan=tan);exec(source,ns)
 return ns[name]
mass=translate('mass_matrix','x,p','M');residual=translate('model_residual','x,u,p','c');kin=translate('model_kinematics','x,p','dq')
def rhs_model(x,u):return np.r_[np.linalg.solve(mass(x,p),-residual(x,u,p)),kin(x,p)]
bar=np.zeros(12);bar[1]=d['V'];h=1e-20
A=np.column_stack([rhs_model(bar.astype(complex)+1j*h*np.eye(12)[j],np.zeros(2)).imag/h for j in range(12)])
B=np.column_stack([rhs_model(bar.astype(complex),1j*h*np.eye(2)[j]).imag/h for j in range(2)])
assert np.max(np.abs(A[np.ix_(idx,idx)]-d['Alat']))<1e-9
assert np.max(np.abs(B[idx,0]-d['Blat']))<1e-9
E=np.array([[1,0,0,0,0],[0,1,0,0,0],[0,0,1,0,0],[0,0,0,eta,0.]])
Az=(E@(d['Alat']+np.outer(d['Blat'],d['f']))@d['T'])@np.linalg.inv(E@d['T']);Bz=E@d['Blat']
P=solve_continuous_are(Az,Bz[:,None],d['Qerror'],np.array([[d['rho']]]))
ellfixed=Bz@P/d['rho'];ells=[d['ell'],ellfixed]
poles=[np.linalg.eigvals(d['T'].T@(d['Alat']-np.outer(d['Blat'],ell@E-d['f']))@d['T']) for ell in ells]
assert np.all(poles[1].real<0)
def control(x,ell=None):
 if ell is None:F=r['Fe']-d['Keq']@(x[idx]-xe)
 else:F=d['f']@x[idx]-ell@(E@(x[idx]-xe))
 lon=np.array([x[1]-x[2]*tan(x[6])-d['V'],x[4]-x[2]*tan(x[6]),x[9]])
 return np.array([F,p['BP']*d['V']-d['Kl']@lon])
def guard(t,x):return np.deg2rad(85)-max(abs(x[6]),abs(x[9]))
guard.terminal=True;guard.direction=-1
runs=[]
for name,ell in [('baseline_replay',None),('fixed_unchanged',ells[0]),('fixed_retuned',ells[1])]:
 sol=solve_ivp(lambda t,x:rhs_model(x,control(x,ell)),[0,r['duration']],x0,method='DOP853',
               rtol=1e-10,atol=1e-12,max_step=.01,events=guard,dense_output=True)
 assert sol.success
 t=np.arange(0,sol.t[-1]+1e-9,.01);X=sol.sol(t).T
 U=np.array([control(x,ell) for x in X])
 metrics=dict(end_time=float(sol.t[-1]),peak_lean_deg=float(np.rad2deg(abs(X[:,6])).max()),
 final_lean_deg=float(np.rad2deg(X[-1,6])),peak_mass_m=float(abs(X[:,8]).max()),peak_force_N=float(abs(U[:,0]).max()))
 print(name,metrics,flush=True)
 runs.append(dict(name=name,t=t,X=X,U=U,metrics=metrics))
 if ell is None:
  original=r['runs'][0];error=np.max(np.abs(sol.sol(original['t']).T-original['X']))
  assert error<1e-5,('baseline replay mismatch',error)
  print('baseline replay maximum state error',error,flush=True)
trial=dict(ells=np.array(ells),r_e=xe[2],sigma3_e=xe[4],theta_e=0,C0=r['C0'],runs=runs)
savemat(folder/'data/fixed_target_trial_python.mat',dict(trial=trial))
summary=dict(description='Current-state Fff; fixed re, theta_e=0; no sigma3-error feedback',
 gains_original=np.r_[ells[0][:3],eta*ells[0][3]].tolist(),gains_retuned=np.r_[ells[1][:3],eta*ells[1][3]].tolist(),
 baseline_replay_max_error=float(error),metrics={q['name']:q['metrics'] for q in runs},
 poles=[[[float(z.real),float(z.imag)] for z in eig] for eig in poles])
(folder/'data/fixed_target_metrics.json').write_text(json.dumps(summary,indent=2))
plt.rcParams.update({'font.family':'serif','font.size':12,'pdf.fonttype':42})
for col,scale,label,stem in [(8,100,r'$r$ (cm)','fixed_target_theta_r'),(2,1,r'$\sigma_3$ (rad/s)','fixed_target_theta_sigma3')]:
 fig,ax=plt.subplots(figsize=(7,5),layout='constrained')
 old=r['runs'][0]['X'];new=runs[2]['X']
 ax.plot(np.rad2deg(old[:,6]),scale*old[:,col],color='#800f40',lw=1.8,label='Moving target (original)')
 ax.plot(np.rad2deg(new[:,6]),scale*new[:,col],color='#1766a6',lw=1.8,label='Fixed target (retuned)')
 ax.plot(np.rad2deg(x0[6]),scale*x0[col],'ko',ms=5)
 for X,color in [(old,'#800f40'),(new,'#1766a6')]:ax.plot(np.rad2deg(X[-1,6]),scale*X[-1,col],'s',color=color,mfc='white',ms=6)
 ax.set_xlabel(r'$\theta$ (deg)');ax.set_ylabel(label);ax.grid(alpha=.2);ax.legend(frameon=False)
 for ext in ['pdf','png']:fig.savefig(folder/f'figures/{stem}.{ext}',dpi=180)
 plt.close(fig)
from export_fixed_target_force import export_force
export_force(folder,r['runs'][0],runs[2])
print('Saved state-space and force comparison plots.',flush=True)
