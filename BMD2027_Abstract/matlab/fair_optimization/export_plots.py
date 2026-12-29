"""Export the reoptimized four- and five-gain nonlinear comparison."""
from pathlib import Path
import numpy as np
from scipy.io import loadmat
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
folder=Path(__file__).resolve().parents[2]
s=loadmat(folder/'data/fair_four_five_trials.mat',simplify_cells=True)
r=loadmat(folder/'data/results.mat',simplify_cells=True)['result'];d=r['design'];C0=r['C0']
series=[(s['four'],'#777777','4 gains (reoptimized)'),(s['five'],'#1766a6','5 gains (reoptimized)')]
plt.rcParams.update({'font.family':'serif','font.size':12,'pdf.fonttype':42})
th=np.linspace(min(z['X'][:,6].min() for z,_,_ in series)-.025,max(z['X'][:,6].max() for z,_,_ in series)+.025,400)
for col,scale,label,stem in [(8,100,r'$r$ (cm)','fair_four_five_theta_r'),(2,1,r'$\sigma_3$ (rad/s)','fair_four_five_theta_sigma3')]:
 fig,ax=plt.subplots(figsize=(7,5),layout='constrained')
 for z,color,name in series:
  X=z['X'];ax.plot(np.rad2deg(X[:,6]),scale*X[:,col],color=color,lw=1.8,label=name)
  ax.plot(np.rad2deg(X[-1,6]),scale*X[-1,col],'s',color=color,mfc='white',ms=6)
 ref=(d['a']-d['b']*d['kappa'])*th+d['b']*C0 if col==8 else C0-d['kappa']*th
 ax.plot(np.rad2deg(th),scale*ref,'-.',color='#0d733b',lw=1.3,label='Equilibrium / invariant intersection')
 ax.set_xlabel(r'$\theta$ (deg)');ax.set_ylabel(label);ax.grid(alpha=.2);ax.legend(frameon=False,fontsize=10)
 for ext in ['pdf','png']:fig.savefig(folder/f'figures/{stem}.{ext}',dpi=180)
 plt.close(fig)
fig,axes=plt.subplots(1,2,figsize=(11,4.5),layout='constrained')
for ax,end,title in zip(axes,[60,1],['(a) Full simulation','(b) Startup transient']):
 for z,color,name in series:ax.plot(z['t'],z['U'][:,0],color=color,lw=1.7,label=name)
 ax.set_xlim(0,end);ax.set_xlabel('Time (s)');ax.set_ylabel(r'$F$ (N)');ax.set_title(title,fontsize=12);ax.grid(alpha=.2)
h,labels=axes[0].get_legend_handles_labels();fig.legend(h,labels,loc='outside upper center',ncol=2,frameon=False)
for ext in ['pdf','png']:fig.savefig(folder/f'figures/fair_four_five_force.{ext}',dpi=180)
plt.close(fig)
# Time response makes the steady-state comparison visible without phase-plane zoom.
fig,axes=plt.subplots(1,2,figsize=(11,4.5),layout='constrained')
for ax,end,title in zip(axes,[5,60],['(a) Initial recovery','(b) Full simulation']):
 for z,color,name in series:ax.plot(z['t'],np.rad2deg(z['X'][:,6]),color=color,lw=1.7,label=name)
 ax.set_xlim(0,end);ax.set_xlabel('Time (s)');ax.set_ylabel(r'$\theta$ (deg)');ax.set_title(title,fontsize=12);ax.grid(alpha=.2)
axes[0].legend(loc='upper right',frameon=False,fontsize=10)
for ext in ['pdf','png']:fig.savefig(folder/f'figures/fair_four_five_lean.{ext}',dpi=180)
plt.close(fig)
