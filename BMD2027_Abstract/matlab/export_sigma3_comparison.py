"""Export the saved fixed-target vs added-sigma3 comparison."""
from pathlib import Path
from scipy.io import loadmat
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
folder=Path(__file__).resolve().parents[1]
r=loadmat(folder/'data/results.mat',simplify_cells=True)['result']
d=r['design'];kappa=d['kappa']
base=loadmat(folder/'data/fixed_target_tuned.mat',simplify_cells=True)['run']
s=loadmat(folder/'data/sigma3_feedback_trials.mat',simplify_cells=True)
runs=[s['direct'],s['matched']]
plt.rcParams.update({'font.family':'serif','font.size':12,'pdf.fonttype':42})
series=[(base,'#777777','Fixed target, no yaw term'),(runs[0],'#1766a6','Fixed target, added yaw term')]
th=np.linspace(min(z['X'][:,6].min() for z,_,_ in series)-.025,max(z['X'][:,6].max() for z,_,_ in series)+.025,400)
for col,scale,label,stem in [(8,100,r'$r$ (cm)','sigma3_feedback_theta_r'),(2,1,r'$\sigma_3$ (rad/s)','sigma3_feedback_theta_sigma3')]:
 fig,ax=plt.subplots(figsize=(7,5),layout='constrained')
 for z,color,name in series:
  Z=z['X'];ax.plot(np.rad2deg(Z[:,6]),scale*Z[:,col],color=color,lw=1.7,label=name)
  ax.plot(np.rad2deg(Z[-1,6]),scale*Z[-1,col],'s',color=color,mfc='white',ms=5)
 ref=(d['a']-d['b']*kappa)*th+d['b']*r['C0'] if col==8 else r['C0']-kappa*th
 ax.plot(np.rad2deg(th),scale*ref,'-.',color='#0d733b',lw=1.2,label='Equilibrium / invariant intersection')
 ax.set_xlabel(r'$\theta$ (deg)');ax.set_ylabel(label);ax.grid(alpha=.2);ax.legend(frameon=False,fontsize=9)
 for ext in ['png','pdf']:fig.savefig(folder/f'figures/{stem}.{ext}',dpi=180)
 plt.close(fig)
fig,axes=plt.subplots(1,2,figsize=(11,4.5),layout='constrained')
for ax,end in zip(axes,[60,1]):
 for z,color,name in series:ax.plot(z['t'],z['U'][:,0],color=color,lw=1.6,label=name)
 ax.set_xlim(0,end);ax.set_xlabel('Time (s)');ax.set_ylabel(r'$F$ (N)');ax.grid(alpha=.2)
h,labels=axes[0].get_legend_handles_labels();fig.legend(h,labels,loc='outside upper center',ncol=2,frameon=False,fontsize=9)
for ext in ['png','pdf']:fig.savefig(folder/f'figures/sigma3_feedback_force.{ext}',dpi=180)
plt.close(fig)
