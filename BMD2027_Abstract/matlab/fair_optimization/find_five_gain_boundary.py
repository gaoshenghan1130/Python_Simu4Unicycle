"""Numerical initial-lean recovery threshold of the two fixed five-gain designs.
Fixed gains, positive initial lean, invariant-compatible target recomputed each run.
Recovery: completed 60s and last 2s lean <1deg, lean rate <0.01 rad/s.
This finds a bracket of the observed transition, not a global ROA proof.
"""
from pathlib import Path
import ctypes,json
import numpy as np
from scipy.io import loadmat,savemat
from scipy.integrate import solve_ivp
here=Path(__file__).resolve().parent;folder=here.parents[1]
r=loadmat(folder/'data/results.mat',simplify_cells=True)['result'];d=r['design'];p=d['p']
settings={True:json.loads((folder/'data/fair_four_five_metrics.json').read_text())['five'],False:json.loads((folder/'data/nofeedforward_four_five_metrics.json').read_text())['five']}
lib=ctypes.CDLL(str(here/'model.so'));ptr=np.ctypeslib.ndpointer(dtype=np.float64,ndim=1,flags='C_CONTIGUOUS')
lib.model.argtypes=[ptr,ctypes.c_double,ctypes.c_double,ptr];lib.model.restype=ctypes.c_int
previous=json.loads((folder/'data/aggressive_initial_lean_metrics.json').read_text())['results']
oldruns=loadmat(folder/'data/aggressive_initial_lean_trials.mat',simplify_cells=True)
records=[];runs={}
def simulate(angle,ff,maxstep=.005,duration=60):
 key=f'{"ff" if ff else "noff"}_{angle:.8f}_{duration:g}_{maxstep:g}'
 existing=next((q for q in records if q['key']==key),None)
 if existing:return existing
 name='five_ff' if ff else 'five_noff'
 if duration==60 and maxstep==.005:
  old=next((q for q in previous if q['controller']==name and abs(q['theta0_deg']-angle)<1e-10),None)
 else:old=None
 if old:
  z=oldruns[f'{name}_theta{int(angle)}'];row=dict(old);row.update(key=key,feedforward=ff,duration=duration,maxstep=maxstep)
 else:
  g=np.array(settings[ff]['gains']);x0=np.zeros(12);x0[1]=d['V'];x0[6]=np.deg2rad(angle)
  C0=d['kappa']*x0[6];re=d['b']*C0
  coeff=np.zeros(12);coeff[0]=-g[0];coeff[3]=-g[1];coeff[8]=-g[2]
  coeff[6]=-g[3]+(p['mr']*p['g'] if ff else 0)
  coeff[2]=-g[4]+(p['mr']*p['R']*d['V'] if ff else 0)
  bias=g[2]*re+g[4]*C0
  def control(x):
   yt=x[2]*np.tan(x[6]);lon=np.array([x[1]-yt-d['V'],x[4]-yt,x[9]])
   return float(coeff@x+bias),float(-d['Kl']@lon)
  def rhs(t,x):
   F,M=control(x);dx=np.empty(12)
   if not lib.model(np.ascontiguousarray(x),F,M,dx):raise ArithmeticError('Singular mass matrix')
   return dx
  def guard(t,x):return np.deg2rad(85)-max(abs(x[6]),abs(x[9]))
  guard.terminal=True;guard.direction=-1
  sol=solve_ivp(rhs,[0,duration],x0,method='DOP853',rtol=1e-10,atol=1e-12,max_step=maxstep,events=guard,dense_output=True)
  t=np.arange(0,sol.t[-1]+1e-9,maxstep)
  if abs(t[-1]-sol.t[-1])>1e-8:t=np.r_[t,sol.t[-1]]
  X=sol.sol(t).T;U=np.array([control(x) for x in X]);tail=t>=max(0,t[-1]-2)
  completed=bool(sol.success and sol.t[-1]>=duration-1e-8)
  near=bool(completed and np.max(abs(np.rad2deg(X[tail,6])))<1 and np.max(abs(X[tail,0]))<.01)
  row=dict(key=key,feedforward=ff,theta0_deg=float(angle),duration=duration,maxstep=maxstep,end_time=float(sol.t[-1]),completed=completed,near_upright=near,peak_lean_deg=float(np.rad2deg(abs(X[:,6])).max()),peak_mass_cm=float(abs(X[:,8]).max()*100),peak_force_N=float(abs(U[:,0]).max()),final_lean_deg=float(np.rad2deg(X[-1,6])),tail_lean_span_deg=float(np.ptp(np.rad2deg(X[tail,6]))))
  z=dict(t=t,X=X,U=U,C0=C0,r_e=re,sigma3_e=C0,gains=g)
 records.append(row);runs['case_'+str(len(records))]=z
 print(row,flush=True)
 (folder/'data/five_gain_boundary_progress.json').write_text(json.dumps(records,indent=2))
 return row
brackets={}
for ff,angles in [(False,np.arange(5,6.001,.25)),(True,np.arange(8,10.001,.25))]:
 coarse=[simulate(float(a),ff) for a in angles]
 passed=[q['theta0_deg'] for q in coarse if q['near_upright']]
 lo=max(passed);hi=min(q['theta0_deg'] for q in coarse if not q['near_upright'] and q['theta0_deg']>lo)
 while hi-lo>.01:
  mid=(lo+hi)/2
  if simulate(mid,ff)['near_upright']:lo=mid
  else:hi=mid
 # Conservative hundredth-degree threshold, plus nearby tenth-degree examples.
 safe=np.floor(lo*100)/100
 safe_run=simulate(float(safe),ff)
 if not safe_run['near_upright']:raise AssertionError('Nonmonotone recovery near lower bracket')
 verification=simulate(float(safe),ff,.0025,120)
 next_angle=np.ceil(hi*100)/100;failed=simulate(float(next_angle),ff,.0025,120)
 brackets['with_ff' if ff else 'without_ff']=dict(lower_recovery_deg=lo,upper_nonrecovery_deg=hi,conservative_hundredth_deg=float(safe),conservative_120s=verification,next_hundredth_120s=failed,observed_coarse_monotonic=all(not coarse[j]['near_upright'] or all(v['near_upright'] for v in coarse[:j]) for j in range(len(coarse))))
summary=dict(definition='Positive initial lean, gains fixed at the original 4deg optimization; target recomputed per initial state. Near upright <1deg and lean rate <0.01 rad/s in last2s. No saturation/travel stops. Finite-grid and transition-bracket test, not a global maximum proof.',brackets=brackets,results=records)
(folder/'data/five_gain_recovery_boundary.json').write_text(json.dumps(summary,indent=2))
savemat(folder/'data/five_gain_recovery_boundary_trials.mat',runs)
print('BOUNDARIES',json.dumps(brackets),flush=True)
