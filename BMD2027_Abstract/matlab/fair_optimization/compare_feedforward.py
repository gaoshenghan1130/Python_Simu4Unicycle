"""Feedforward ablation: same optimized gains and target, FF switched on/off.
No gain reoptimization, feedforward compensation, clipping, or manuscript edits.
"""
from pathlib import Path
import json
import numpy as np
from scipy.io import loadmat,savemat
from scipy.integrate import solve_ivp
here=Path(__file__).resolve().parent
original=here.parent/'fixed_target_trial.py';__file__=str(original)
exec(compile(original.read_text().split('runs=[]')[0],str(original),'exec'))
settings=json.loads((folder/'data/fair_four_five_metrics.json').read_text())
reference=loadmat(folder/'data/fair_four_five_trials.mat',simplify_cells=True)
runs={};summary=dict(description='Same optimized gains, initial condition and fixed target; entire current-state Fff toggled. No retuning.',speed=d['speed'],initial_lean_deg=4,theta_e=0,r_e=float(xe[2]),sigma3_e=float(xe[4]),equilibrium_force=float(r['Fe']))
for name in ['four','five']:
 gains=np.array(settings[name]['gains'])
 for ff in [True,False]:
  def controller(x):
   feedback=-gains[:4]@np.array([x[0],x[3],x[8]-xe[2],x[6]-xe[3]])-gains[4]*(x[2]-xe[4])
   force=feedback+(d['f']@x[idx] if ff else 0.)
   lon=np.array([x[1]-x[2]*tan(x[6])-d['V'],x[4]-x[2]*tan(x[6]),x[9]])
   return np.array([force,p['BP']*d['V']-d['Kl']@lon])
  sol=solve_ivp(lambda t,x:rhs_model(x,controller(x)),[0,60],x0,method='DOP853',rtol=1e-10,atol=1e-12,max_step=.005,events=guard,dense_output=True)
  assert sol.success
  t=np.arange(0,sol.t[-1]+1e-9,.005);X=sol.sol(t).T;U=np.array([controller(x) for x in X]);tail=t>=max(0,t[-1]-5)
  # Verify the entire FF term is removed; gains and references are identical.
  ffvalues=X[:,idx]@d['f']
  Fb=-X[:,[0,3,8,6]]@gains[:4]+gains[2]*xe[2]+gains[3]*xe[3]-gains[4]*(X[:,2]-xe[4])
  assert np.max(abs(U[:,0]-Fb-(ffvalues if ff else 0)))<1e-8
  key=name+('_with_ff' if ff else '_without_ff')
  metrics=dict(end_time=float(sol.t[-1]),completed=bool(sol.t[-1]>=60-1e-8),peak_lean_deg=float(np.rad2deg(abs(X[:,6])).max()),peak_mass_cm=float(100*abs(X[:,8]).max()),peak_force_N=float(abs(U[:,0]).max()),final_lean_deg=float(np.rad2deg(X[-1,6])),tail_lean_mean_deg=float(np.rad2deg(X[tail,6]).mean()),tail_lean_span_deg=float(np.ptp(np.rad2deg(X[tail,6]))),final_mass_cm=float(100*X[-1,8]),final_sigma3=float(X[-1,2]))
  if ff:
   maxerr=float(np.max(np.abs(sol.sol(reference[name]['t']).T-reference[name]['X'])))
   assert maxerr<1e-6
   metrics['replay_max_state_error']=maxerr
  summary[key]=dict(gains=gains.tolist(),metrics=metrics)
  runs[key]=dict(t=t,X=X,U=U,Fff=ffvalues,feedback=Fb,metrics=metrics)
  print(key,metrics,flush=True)
(folder/'data/feedforward_ablation_metrics.json').write_text(json.dumps(summary,indent=2))
savemat(folder/'data/feedforward_ablation_trials.mat',runs)
# Separate columns for 4 and 5 gains; only FF is changed within each panel.
import runpy
runpy.run_path(str(here/'export_feedforward.py'))
