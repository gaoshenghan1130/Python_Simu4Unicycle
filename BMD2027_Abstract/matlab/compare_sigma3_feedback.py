"""Compare fixed-target feedback with/without yaw error feedback.
Direct scan fixes ell1..4. Matched scan adjusts ell4 to preserve linear poles.
All saved manuscript and prior fixed-target results are left unchanged.
"""
from pathlib import Path
import json
import numpy as np
from scipy.io import loadmat,savemat
from scipy.integrate import solve_ivp
source=Path(__file__).with_name('fixed_target_trial.py').read_text().split('runs=[]')[0]
exec(compile(source,str(Path(__file__).with_name('fixed_target_trial.py')),'exec'))
fixed=loadmat(folder/'data/fixed_target_tuned.mat',simplify_cells=True)
base=fixed['run'];ell0=fixed['ell'];kappa=d['kappa']
def ctrl(x,l5,matched):
 ell=ell0.copy()
 if matched:ell[3]+=kappa*l5/eta
 u=control(x,ell);u[0]-=l5*(x[2]-xe[4]);return u
# Replay equality at zero yaw gain and check the matched linear matrices.
assert np.max(abs(ctrl(x0,0,False)-control(x0,ell0)))<1e-10
K0=ell0@E-d['f'];M0=d['T'].T@(d['Alat']-np.outer(d['Blat'],K0))@d['T']
for l5 in [-160,160]:
 e=ell0.copy();e[3]+=kappa*l5/eta
 K=e@E-d['f']+np.array([0,0,0,0,l5])
 assert np.max(abs(d['T'].T@(d['Alat']-np.outer(d['Blat'],K))@d['T']-M0))<1e-9

def simulate(l5,matched,duration=15,strict=False):
 sol=solve_ivp(lambda t,x:rhs_model(x,ctrl(x,l5,matched)),[0,duration],x0,method='DOP853',
 rtol=1e-10 if strict else 2e-7,atol=1e-12 if strict else 1e-9,max_step=.005 if strict else .04,events=guard,dense_output=True)
 assert sol.success
 t=np.arange(0,sol.t[-1]+1e-9,.005 if strict else .01);X=sol.sol(t).T;U=np.array([ctrl(x,l5,matched) for x in X])
 met=dict(end=float(sol.t[-1]),lean=float(np.rad2deg(abs(X[:,6])).max()),rod=float(100*abs(X[:,8]).max()),force=float(abs(U[:,0]).max()),final=float(np.rad2deg(X[-1,6])))
 return dict(t=t,X=X,U=U,metrics=met)
scan=[]
for matched,values in [(False,[-80,-40,-20,-10,-5,-2,0,2,5,10,20,40,80,160]),(True,[-320,-160,-80,-40,-20,20,40,80,160,320,640])]:
 for l5 in values:
  z=simulate(l5,matched)
  row=dict(l5=l5,matched=matched,metrics=z['metrics']);scan.append(row);print(row,flush=True)
(folder/'data/sigma3_feedback_scan.json').write_text(json.dumps(scan,indent=2))
# Pick a modest-force, settled candidate for each comparison; report tradeoffs.
chosen=[];runs=[]
for matched in [False,True]:
 candidates=[q for q in scan if q['matched']==matched and q['l5']!=0 and q['metrics']['end']>=15-1e-8 and q['metrics']['force']<80 and abs(q['metrics']['final'])<1]
 assert candidates
 def score(q):
  m=q['metrics'];return m['lean']/14.9032+m['rod']/16.7727+.2*m['force']/60+.4*abs(m['final'])/.4333
 q=min(candidates,key=score);z=simulate(q['l5'],matched,60,True)
 assert z['metrics']['end']>=60-1e-8
 gains=np.r_[ell0[:3],eta*ell0[3]+(kappa*q['l5'] if matched else 0),q['l5']]
 chosen.append(dict(l5=q['l5'],matched=matched,gains=gains.tolist(),metrics=z['metrics']));runs.append(z)
print('SELECTED',chosen,flush=True)
(folder/'data/sigma3_feedback_metrics.json').write_text(json.dumps(dict(comparisons=chosen,baseline=base['metrics']),indent=2))
savemat(folder/'data/sigma3_feedback_trials.mat',dict(direct=runs[0],matched=runs[1],gains_direct=chosen[0]['gains'],gains_matched=chosen[1]['gains']))
import runpy
runpy.run_path(str(Path(__file__).with_name('export_sigma3_comparison.py')))
