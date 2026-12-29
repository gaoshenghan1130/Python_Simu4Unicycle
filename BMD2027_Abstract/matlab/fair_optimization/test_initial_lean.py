"""Fixed optimized gains tested at larger initial lean angles.
Only the invariant-compatible fixed target is recomputed per initial condition.
"""
from pathlib import Path
import ctypes,json
import numpy as np
from scipy.io import loadmat,savemat
from scipy.integrate import solve_ivp
here=Path(__file__).resolve().parent;folder=here.parents[1]
r=loadmat(folder/'data/results.mat',simplify_cells=True)['result'];d=r['design'];p=d['p']
ff=json.loads((folder/'data/fair_four_five_metrics.json').read_text());nf=json.loads((folder/'data/nofeedforward_four_five_metrics.json').read_text())
lib=ctypes.CDLL(str(here/'model.so'));ptr=np.ctypeslib.ndpointer(dtype=np.float64,ndim=1,flags='C_CONTIGUOUS')
lib.model.argtypes=[ptr,ctypes.c_double,ctypes.c_double,ptr];lib.model.restype=ctypes.c_int
configs=[('four_ff',True,np.array(ff['four']['gains'])),('four_noff',False,np.array(nf['four']['gains'])),('five_ff',True,np.array(ff['five']['gains'])),('five_noff',False,np.array(nf['five']['gains']))]
angles=[4,5,6,7,8,10,12,16,20];allruns={};rows=[]
oldmat=folder/'data/aggressive_initial_lean_trials.mat';oldjson=folder/'data/aggressive_initial_lean_metrics.json'
if oldmat.exists() and oldjson.exists():
 allruns={k:v for k,v in loadmat(oldmat,simplify_cells=True).items() if not k.startswith('__')}
 rows=json.loads(oldjson.read_text())['results']
reference_ff=loadmat(folder/'data/fair_four_five_trials.mat',simplify_cells=True)
reference_nf=loadmat(folder/'data/nofeedforward_four_five_trials.mat',simplify_cells=True)
for theta0 in angles:
 x0=np.zeros(12);x0[1]=d['V'];x0[6]=np.deg2rad(theta0)
 C0=d['kappa']*x0[6];re=d['b']*C0
 for name,useff,gains in configs:
  if f'{name}_theta{theta0}' in allruns:continue
  coeff=np.zeros(12);coeff[0]=-gains[0];coeff[3]=-gains[1];coeff[8]=-gains[2]
  coeff[6]=-gains[3]+(p['mr']*p['g'] if useff else 0.)
  coeff[2]=-gains[4]+(p['mr']*p['R']*d['V'] if useff else 0.)
  bias=gains[2]*re+gains[4]*C0
  def controller(x):
   yawtilt=x[2]*np.tan(x[6]);lon=np.array([x[1]-yawtilt-d['V'],x[4]-yawtilt,x[9]])
   return float(coeff@x+bias),float(-d['Kl']@lon)
  def rhs(t,x):
   F,M=controller(x);dx=np.empty(12)
   if not lib.model(np.ascontiguousarray(x),F,M,dx):raise ArithmeticError('Singular mass matrix')
   return dx
  def guard(t,x):return np.deg2rad(85)-max(abs(x[6]),abs(x[9]))
  guard.terminal=True;guard.direction=-1
  sol=solve_ivp(rhs,[0,60],x0,method='DOP853',rtol=1e-10,atol=1e-12,max_step=.005,events=guard,dense_output=True)
  if not sol.success:print('SOLVER FAILED',name,theta0,sol.message,flush=True)
  t=np.arange(0,sol.t[-1]+1e-9,.005)
  if abs(t[-1]-sol.t[-1])>1e-8:t=np.r_[t,sol.t[-1]]
  X=sol.sol(t).T;U=np.array([controller(x) for x in X]);tail=t>=max(0,t[-1]-2)
  completed=bool(sol.success and sol.t[-1]>=60-1e-8)
  near=bool(completed and np.max(abs(np.rad2deg(X[tail,6])))<1 and np.max(abs(X[tail,0]))<.01)
  met=dict(controller=name,theta0_deg=theta0,end_time=float(sol.t[-1]),completed=completed,near_upright=near,
           peak_lean_deg=float(np.rad2deg(abs(X[:,6])).max()),peak_mass_cm=float(abs(X[:,8]).max()*100),
           peak_force_N=float(abs(U[:,0]).max()),final_lean_deg=float(np.rad2deg(X[-1,6])),tail_lean_span_deg=float(np.ptp(np.rad2deg(X[tail,6]))))
  if theta0==4:
   ref=(reference_ff if useff else reference_nf)['four' if name.startswith('four') else 'five']
   met['replay_max_state_error']=float(np.max(abs(sol.sol(ref['t']).T-ref['X'])))
   assert met['replay_max_state_error']<1e-6
  rows.append(met);allruns[f'{name}_theta{theta0}']=dict(t=t,X=X,U=U,C0=C0,r_e=re,sigma3_e=C0,gains=gains,metrics=met)
  print(met,flush=True)
(folder/'data/aggressive_initial_lean_metrics.json').write_text(json.dumps(dict(angles=angles,definition='Same gains across all angles; fixed target recomputed from each initial invariant. near_upright requires last 2s lean within 1deg and lean rate <0.01 rad/s. No clipping or travel stops.',results=rows),indent=2))
savemat(folder/'data/aggressive_initial_lean_trials.mat',allruns)
print('ALL ANGLES COMPLETED',flush=True)
