"""Moving-reference gain scan and nonlinear validation; preserves prior trials."""
from pathlib import Path
import json
import numpy as np
from scipy.signal import place_poles
from scipy.integrate import solve_ivp
from scipy.io import savemat,loadmat
source=Path(__file__).with_name('fixed_target_trial.py').read_text().split('runs=[]')[0]
exec(compile(source,str(Path(__file__).with_name('fixed_target_trial.py')),'exec'))
Em=d['E'];Am=(Em@(d['Alat']+np.outer(d['Blat'],d['f']))@d['T'])@np.linalg.inv(Em@d['T']);Bm=Em@d['Blat']
def moving_control(x,ell):
 F=d['f']@x[idx]-ell@(Em@(x[idx]-xe))
 lon=np.array([x[1]-x[2]*tan(x[6])-d['V'],x[4]-x[2]*tan(x[6]),x[9]])
 return np.array([F,p['BP']*d['V']-d['Kl']@lon])
assert np.max(np.abs(moving_control(x0,d['ell'])-control(x0)))<1e-9
scanfile=folder/'data/moving_target_gain_scan.json'
candidates=json.loads(scanfile.read_text()) if scanfile.exists() else []
pole_sets=[]
# Also test real-pole / conjugate-pair designs near the successful fixed-target tuning.
for fast in [5,6,8,12,20]:
 for slow in [.8,1.,1.2,1.4]:
  pole_sets.append(np.array([-fast,-4.901*slow,(-6.695+2.652j)*slow,(-6.695-2.652j)*slow]))
for poles in pole_sets:
  ell=place_poles(Am,Bm[:,None],poles).gain_matrix.real.ravel()
  if abs(moving_control(x0,ell)[0])>65:continue
  sol=solve_ivp(lambda t,x:rhs_model(x,moving_control(x,ell)),[0,15],x0,method='DOP853',rtol=2e-7,atol=1e-9,max_step=.04,events=guard,dense_output=True)
  t=np.arange(0,sol.t[-1]+1e-9,.01);X=sol.sol(t).T;U=np.array([moving_control(x,ell) for x in X])
  met=dict(end=float(sol.t[-1]),lean=float(np.rad2deg(abs(X[:,6])).max()),rod=float(abs(X[:,8]).max()*100),force=float(abs(U[:,0]).max()),final=float(np.rad2deg(X[-1,6])))
  candidates.append(dict(ell=ell.tolist(),poles=[[float(z.real),float(z.imag)] for z in poles],metrics=met))
  print(len(candidates),met,flush=True)
(folder/'data/moving_target_gain_scan.json').write_text(json.dumps(candidates,indent=2))
feasible=[q for q in candidates if q['metrics']['end']>=15-1e-7 and q['metrics']['lean']<19.604 and q['metrics']['rod']<26.23 and q['metrics']['force']<=60.1 and abs(q['metrics']['final'])<.5]
assert feasible,'No candidate met the screening requirements.'
def score(q):
 m=q['metrics'];return m['lean']/19.6+m['rod']/26.22+.3*m['force']/60+.2*abs(m['final'])
chosen=min(feasible,key=score);ell=np.array(chosen['ell']);print('CHOSEN',chosen,flush=True)
sol=solve_ivp(lambda t,x:rhs_model(x,moving_control(x,ell)),[0,60],x0,method='DOP853',rtol=1e-10,atol=1e-12,max_step=.005,events=guard,dense_output=True)
assert sol.success and sol.t[-1]>=60-1e-8
t=np.arange(0,60.00001,.005);X=sol.sol(t).T;U=np.array([moving_control(x,ell) for x in X])
met=dict(end=60.,lean=float(np.rad2deg(abs(X[:,6])).max()),rod=float(abs(X[:,8]).max()*100),force=float(abs(U[:,0]).max()),final=float(np.rad2deg(X[-1,6])))
new=dict(t=t,X=X,U=U,metrics=met)
summary=dict(ell_internal=ell.tolist(),gains=np.r_[ell[:3],eta*ell[3]].tolist(),metrics=met,poles=chosen['poles'],method='Moving-reference pole placement; nonlinear scan; current-state Fff')
(folder/'data/moving_target_tuned_metrics.json').write_text(json.dumps(summary,indent=2))
savemat(folder/'data/moving_target_tuned.mat',dict(run=new,ell=ell,gains=summary['gains']))
from export_tuned_comparison import export_comparison
export_comparison(folder)
print('FINAL',summary,flush=True)
