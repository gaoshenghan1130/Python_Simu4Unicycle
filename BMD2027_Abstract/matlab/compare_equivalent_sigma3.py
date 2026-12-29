"""Preserve the original fixed-target linear law exactly on its invariant leaf.
No optimization of original gains: ell4_new=ell4_old+kappa*ell5.
"""
from pathlib import Path
import json
import numpy as np
from scipy.io import savemat
source=Path(__file__).with_name('compare_sigma3_feedback.py').read_text().split('scan=[]')[0]
exec(compile(source,str(Path(__file__).with_name('compare_sigma3_feedback.py')),'exec'))
values=[-80,-40,-20,0,10,20]
rows=[];runs=[]
rng=np.random.default_rng(2027)
for l5 in values:
 # Check the AFFINE input on points of the actual initial invariant leaf.
 maxerr=0.
 for _ in range(20):
  x=x0.copy();x[idx]=xe+d['T']@rng.normal(size=4)
  maxerr=max(maxerr,float(abs(ctrl(x,l5,True)[0]-control(x,ell0)[0])))
 assert maxerr<1e-9
 z=base if l5==0 else simulate(l5,True,60,True)
 Z=z['X'];U=z['U']
 # Check that nonlinear changes are exactly feedback of linear-invariant drift.
 delta=Z[:,idx]@d['w']-r['C0']
 fbase=np.array([control(x,ell0)[0] for x in Z])
 assert np.max(abs(U[:,0]-fbase+l5*delta))<1e-8
 g=np.r_[ell0[:3],eta*ell0[3]+kappa*l5,l5]
 if l5==0:
  met=dict(end=float(z['t'][-1]),lean=float(np.rad2deg(abs(Z[:,6])).max()),rod=float(100*abs(Z[:,8]).max()),force=float(abs(U[:,0]).max()),final=float(np.rad2deg(Z[-1,6])))
 else:met=z['metrics']
 row=dict(l5=l5,gains=g.tolist(),metrics=met,linear_force_max_error=maxerr,final_invariant_drift=float(delta[-1]))
 rows.append(row);runs.append(z);print(row,flush=True)
(folder/'data/sigma3_equivalent_metrics.json').write_text(json.dumps(dict(kappa=kappa,formula='ell4_new=ell4_original+kappa*ell5',comparisons=rows),indent=2))
savemat(folder/'data/sigma3_equivalent_trials.mat',dict(l5_values=np.array(values),runs=runs,gains=np.array([q['gains'] for q in rows])))
# Show the baseline and representative linearly equivalent controllers.
plt.rcParams.update({'font.family':'serif','font.size':12,'pdf.fonttype':42})
series=[(runs[3],'#777777',r'$\ell_5=0$ (original)'),(runs[2],'#1766a6',r'$\ell_5=-20$ (equivalent)'),(runs[0],'#b55a10',r'$\ell_5=-80$ (equivalent)')]
th=np.linspace(min(z['X'][:,6].min() for z,_,_ in series)-.025,max(z['X'][:,6].max() for z,_,_ in series)+.025,400)
for col,scale,label,stem in [(8,100,r'$r$ (cm)','sigma3_equivalent_theta_r'),(2,1,r'$\sigma_3$ (rad/s)','sigma3_equivalent_theta_sigma3')]:
 fig,ax=plt.subplots(figsize=(7,5),layout='constrained')
 for z,color,name in series:
  Z=z['X'];ax.plot(np.rad2deg(Z[:,6]),scale*Z[:,col],color=color,lw=1.7,label=name)
  ax.plot(np.rad2deg(Z[-1,6]),scale*Z[-1,col],'s',color=color,mfc='white',ms=5)
 ref=(d['a']-d['b']*kappa)*th+d['b']*r['C0'] if col==8 else r['C0']-kappa*th
 ax.plot(np.rad2deg(th),scale*ref,'-.',color='#0d733b',lw=1.2,label='Equilibrium / invariant intersection')
 ax.set_xlabel(r'$\theta$ (deg)');ax.set_ylabel(label);ax.grid(alpha=.2);ax.legend(frameon=False,fontsize=10)
 for ext in ['png','pdf']:fig.savefig(folder/f'figures/{stem}.{ext}',dpi=180)
 plt.close(fig)
fig,axes=plt.subplots(1,2,figsize=(11,4.5),layout='constrained')
for ax,end in zip(axes,[60,1]):
 for z,color,name in series:ax.plot(z['t'],z['U'][:,0],color=color,lw=1.6,label=name)
 ax.set_xlim(0,end);ax.set_xlabel('Time (s)');ax.set_ylabel(r'$F$ (N)');ax.grid(alpha=.2)
h,labels=axes[0].get_legend_handles_labels();fig.legend(h,labels,loc='outside upper center',ncol=3,frameon=False,fontsize=10)
for ext in ['png','pdf']:fig.savefig(folder/f'figures/sigma3_equivalent_force.{ext}',dpi=180)
plt.close(fig)
