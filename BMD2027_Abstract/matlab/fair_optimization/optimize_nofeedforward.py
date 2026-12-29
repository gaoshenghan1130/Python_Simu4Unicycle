"""No-feedforward four/five gain optimization using the original shared objective.
Five-gain parametrization uses the effective linear theta gain plus invariant
error feedback; all five physical gains remain free within the search domain.
"""
from pathlib import Path
import ctypes,json,time,sys
import numpy as np
from scipy.optimize import differential_evolution,minimize
from scipy.io import loadmat,savemat
opt_dir=Path(__file__).resolve().parent
original=opt_dir.parent/'fixed_target_trial.py'
__file__=str(original)
exec(compile(original.read_text().split('runs=[]')[0],str(original),'exec'))
lib=ctypes.CDLL(str(opt_dir/'model_nofeedforward.so'));ptr=np.ctypeslib.ndpointer(dtype=np.float64,ndim=1,flags='C_CONTIGUOUS')
lib.model.argtypes=[ptr,ctypes.c_double,ctypes.c_double,ptr];lib.model.restype=ctypes.c_int
lib.evaluate.argtypes=[ptr,ptr,ptr,ctypes.c_double,ctypes.c_double,ptr];lib.evaluate.restype=ctypes.c_double
fixed=loadmat(folder/'data/fixed_target_tuned.mat',simplify_cells=True)
ff_reference=json.loads((folder/'data/fair_four_five_metrics.json').read_text())
basephys=np.array(ff_reference['four']['gains'])
cfg=np.ascontiguousarray([p['R'],d['V'],p['mr'],p['g'],d['kappa'],r['C0'],xe[2],*d['Kl']],dtype=float)
# Validate generated derivatives at random states, and RK4 against the saved run.
rng=np.random.default_rng(2028)
err=0.
for _ in range(30):
 x=x0+rng.normal(size=12)*.03;u=rng.normal(size=2);dx=np.zeros(12)
 assert lib.model(np.ascontiguousarray(x),*u,dx)
 err=max(err,float(max(abs(dx-rhs_model(x,u)))))
assert err<1e-9
out=np.zeros(6);basecost=lib.evaluate(basephys,cfg,x0,.002,20.,out)
assert abs(np.rad2deg(out[0])-13.6345059635)<.002 and abs(out[1]-.1706912102)<2e-5
print('C model verified',err,'baseline cost',basecost,'metrics',out,flush=True)
scales=np.array([80.,150.,850.,415.,80.]);bounds=[(-3,3)]*4+[(-4,4)]
cache={};evals=0

def objective(params):
 global evals
 q=np.r_[params,0.] if len(params)==4 else np.array(params)
 gains=np.ascontiguousarray(q*scales)
 # Physical theta coefficient is g3+kappa*g4; g3 is effective on the leaf.
 K=np.array([gains[0],gains[1],gains[2],gains[3]+d['kappa']*gains[4],gains[4]])
 poles=np.linalg.eigvals(d['T'].T@(d['Alat']-np.outer(d['Blat'],K))@d['T'])
 if poles.real.max()>=-.05 or abs(poles).max()>300:return 1e7+max(0,poles.real.max())*1e4
 key=tuple(np.round(q,12))
 if key in cache:return cache[key]
 stats=np.zeros(6);value=lib.evaluate(gains,cfg,x0,.002,20.,stats);evals+=1
 cache[key]=float(value)
 return value

starts=[];baseparams=basephys/scales
starts.append(baseparams)
gref=np.array(ff_reference['five']['gains']);gref[3]-=d['kappa']*gref[4]
starts.append(gref/scales)
# Other previously verified designs supply diverse starts, not fixed gains.
for row in json.loads((folder/'data/fixed_target_gain_scan.json').read_text()):
 if row['metrics']['end']>=15-1e-8:
  e=np.array(row['ell']);q=np.r_[e[:3],eta*e[3],0.]/scales
  if np.all(abs(q)<3):starts.append(q)

def optimize_n(n,seed,initialbest=None):
 random=np.random.default_rng(seed);pop=[]
 for q in starts:pop.append(q[:n])
 if initialbest is not None:pop.append(np.r_[initialbest,0.])
 center=baseparams[:n] if initialbest is None else np.r_[initialbest,0.]
 # Same population size and iterations for both architectures.
 while len(pop)<48:
  q=center+random.normal(size=n)*random.choice([.07,.18,.4])
  if n==5:q[4]=random.uniform(-1.4,.3)
  q=np.clip(q,np.array(bounds[:n])[:,0],np.array(bounds[:n])[:,1])
  if objective(q)<1e6:pop.append(q)
 pop=np.array(pop[:48]);best=[np.inf];iteration=[0]
 def callback(xk,convergence):
  iteration[0]+=1;v=objective(xk)
  if v<best[0]:best[0]=v
  if iteration[0]%5==0:print(n,'gains iteration',iteration[0],'cost',v,'model evaluations',evals,flush=True)
 result=differential_evolution(objective,bounds[:n],init=pop,maxiter=30,popsize=8,mutation=(.35,.85),recombination=.8,
                              seed=seed,polish=False,callback=callback,tol=1e-7,updating='immediate')
 # Identical local-refinement budget; all gains in each controller are variable.
 local=minimize(objective,result.x,method='Nelder-Mead',bounds=bounds[:n],options={'maxfev':700,'xatol':1e-5,'fatol':1e-7})
 if local.fun<result.fun:result=local
 print('OPTIMIZED',n,result.fun,result.x,flush=True)
 return result
start=time.monotonic();four=optimize_n(4,204)
np.savez(opt_dir/'nofeedforward_four_checkpoint.npz',x=four.x,fun=four.fun)
five=optimize_n(5,205,four.x)
# Nested search must retain the feasible embedded four-gain solution.
if five.fun>four.fun:five.x=np.r_[four.x,0.];five.fun=four.fun
summary=dict(objective='20s integral[(theta/10deg)^2+((r-re)/0.1m)^2+0.05*(sigma1/0.5)^2+0.05*(rdot/0.1m/s)^2+0.1*(F/60N)^2]+2*last5s_mean[(theta/1deg)^2+((r-re)/0.01m)^2+((sigma3-sigma3e)/0.1)^2]+0.1*(peakF/60N)^2',
 feedforward=False,tuning_horizon=20,dt=.002,search_bounds=bounds,population=48,generations=30,local_budget=700,
 c_model_max_error=err,baseline_cost=basecost,elapsed_seconds=time.monotonic()-start)
from scipy.integrate import solve_ivp
runs=[]
for name,res in [('four',four),('five',five)]:
 params=np.r_[res.x,0.] if name=='four' else res.x
 g=params*scales
 physical=g.copy();physical[3]+=d['kappa']*g[4]
 def controller(x):
  lon=np.array([x[1]-x[2]*tan(x[6])-d['V'],x[4]-x[2]*tan(x[6]),x[9]])
  F=-physical[:4]@np.array([x[0],x[3],x[8]-xe[2],x[6]])-physical[4]*(x[2]-xe[4])
  return np.array([F,-d['Kl']@lon])
 sol=solve_ivp(lambda t,x:rhs_model(x,controller(x)),[0,60],x0,method='DOP853',rtol=1e-10,atol=1e-12,max_step=.005,events=guard,dense_output=True)
 assert sol.success and sol.t[-1]>=60-1e-8
 t=np.arange(0,60.00001,.005);X=sol.sol(t).T;U=np.array([controller(x) for x in X])
 stats=np.zeros(6);jfine=lib.evaluate(np.ascontiguousarray(g),cfg,x0,.001,20.,stats)
 assert abs(jfine-res.fun)/max(1.,res.fun)<.002
 met=dict(end=60.,peak_lean_deg=float(np.rad2deg(abs(X[:,6])).max()),peak_mass_cm=float(abs(X[:,8]).max()*100),peak_force_N=float(abs(U[:,0]).max()),final_lean_deg=float(np.rad2deg(X[-1,6])))
 summary[name]=dict(cost=float(res.fun),refined_cost=float(jfine),gains=physical.tolist(),metrics=met)
 runs.append(dict(t=t,X=X,U=U,gains=physical,metrics=met))
 print('VALIDATED',name,summary[name],flush=True)
(folder/'data/nofeedforward_four_five_metrics.json').write_text(json.dumps(summary,indent=2))
savemat(folder/'data/nofeedforward_four_five_trials.mat',dict(four=runs[0],five=runs[1],baseline=fixed['run']))
print('DONE',json.dumps(summary),flush=True)
