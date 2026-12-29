"""Tune the fixed target with pole placement and nonlinear screening.
Keeps current-state feedforward and the same fixed target and longitudinal loop.
"""
from pathlib import Path
import json
import numpy as np
from scipy.signal import place_poles
from scipy.integrate import solve_ivp
from scipy.io import savemat
source=Path(__file__).with_name('fixed_target_trial.py').read_text().split('runs=[]')[0]
exec(compile(source,str(Path(__file__).with_name('fixed_target_trial.py')),'exec'))
candidates=[]
pole_sets=[]
for fast in [8,12,20,30,50,80,120]:
 for slow in [0.7,1.,1.3]:
  pole_sets.append([-fast,-3.77*slow,(-5.15+2.04j)*slow,(-5.15-2.04j)*slow])
for poles in pole_sets:
  poles=np.array(poles)
  ell=place_poles(Az,Bz[:,None],poles).gain_matrix.real.ravel()
  sol=solve_ivp(lambda t,x:rhs_model(x,control(x,ell)),[0,15],x0,method='DOP853',
                rtol=2e-7,atol=1e-9,max_step=.04,events=guard,dense_output=True)
  t=np.arange(0,sol.t[-1]+1e-9,.01);X=sol.sol(t).T
  U=np.array([control(x,ell) for x in X])
  met=dict(end=float(sol.t[-1]),lean=float(np.rad2deg(abs(X[:,6])).max()),
           rod=float(abs(X[:,8]).max()*100),force=float(abs(U[:,0]).max()),final=float(np.rad2deg(X[-1,6])))
  candidates.append(dict(ell=ell.tolist(),poles=[[float(z.real),float(z.imag)] for z in poles],metrics=met))
  print(len(candidates),met,flush=True)
(folder/'data/fixed_target_gain_scan.json').write_text(json.dumps(candidates,indent=2))
feasible=[q for q in candidates if q['metrics']['end']>=15-1e-7 and q['metrics']['lean']<19.6 and q['metrics']['rod']<26.22 and q['metrics']['force']<300 and abs(q['metrics']['final'])<1]
if not feasible:
 print('No acceptable candidates.',flush=True);raise SystemExit(2)
# Rank by retained theta-r improvement, favoring force under the old 35N peak.
def score(q):
 m=q['metrics'];return m['lean']/19.6+m['rod']/26.22+.3*m['force']/35+.3*abs(m['final'])
chosen=min(feasible,key=score);ell=np.array(chosen['ell']);print('CHOSEN',chosen,flush=True)
sol=solve_ivp(lambda t,x:rhs_model(x,control(x,ell)),[0,60],x0,method='DOP853',rtol=1e-10,atol=1e-12,max_step=.005,events=guard,dense_output=True)
assert sol.success and sol.t[-1]>=60-1e-8
t=np.arange(0,60.00001,.005);X=sol.sol(t).T;U=np.array([control(x,ell) for x in X])
met=dict(end=60.,lean=float(np.rad2deg(abs(X[:,6])).max()),rod=float(abs(X[:,8]).max()*100),force=float(abs(U[:,0]).max()),final=float(np.rad2deg(X[-1,6])))
new=dict(t=t,X=X,U=U,metrics=met)
summary=dict(ell_internal=ell.tolist(),gains=np.r_[ell[:3],eta*ell[3]].tolist(),r_e=float(xe[2]),sigma3_e=float(xe[4]),metrics=met,poles=chosen['poles'],method='Pole-placement scan; fixed target; no sigma3 error term')
(folder/'data/fixed_target_tuned_metrics.json').write_text(json.dumps(summary,indent=2))
savemat(folder/'data/fixed_target_tuned.mat',dict(run=new,ell=ell,gains=summary['gains'],r_e=xe[2],theta_e=0,sigma3_e=xe[4]))
# Plots include the linear-design equilibrium/invariant intersection.
plt.rcParams.update({'font.family':'serif','font.size':12,'pdf.fonttype':42})
old=r['runs'][0]['X'];th=np.linspace(min(old[:,6].min(),X[:,6].min())-.025,max(old[:,6].max(),X[:,6].max())+.025,400)
for col,scale,label,stem in [(8,100,r'$r$ (cm)','fixed_target_theta_r'),(2,1,r'$\sigma_3$ (rad/s)','fixed_target_theta_sigma3')]:
 fig,ax=plt.subplots(figsize=(7,5),layout='constrained')
 ax.plot(np.rad2deg(old[:,6]),scale*old[:,col],color='#800f40',lw=1.8,label='Moving target (original)')
 ax.plot(np.rad2deg(X[:,6]),scale*X[:,col],color='#1766a6',lw=1.8,label='Fixed target (lower force)')
 ref=(d['a']-d['b']*d['kappa'])*th+d['b']*r['C0'] if col==8 else r['C0']-d['kappa']*th
 ax.plot(np.rad2deg(th),scale*ref,'-.',color='#0d733b',lw=1.3,label='Equilibrium / invariant intersection')
 ax.plot(np.rad2deg(x0[6]),scale*x0[col],'ko',ms=5)
 for Z,color in [(old,'#800f40'),(X,'#1766a6')]:ax.plot(np.rad2deg(Z[-1,6]),scale*Z[-1,col],'s',color=color,mfc='white',ms=6)
 ax.set_xlabel(r'$\theta$ (deg)');ax.set_ylabel(label);ax.grid(alpha=.2);ax.legend(frameon=False,fontsize=10)
 for ext in ['pdf','png']:fig.savefig(folder/f'figures/{stem}.{ext}',dpi=180)
 plt.close(fig)
from export_fixed_target_force import export_force
export_force(folder,r['runs'][0],new)
print('FINAL',summary,flush=True)
