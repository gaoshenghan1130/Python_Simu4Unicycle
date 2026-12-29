"""Plot saved FF-on/off runs without rerunning nonlinear simulations."""
from pathlib import Path
import numpy as np
from scipy.io import loadmat
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
folder=Path(__file__).resolve().parents[2]
r=loadmat(folder/'data/results.mat',simplify_cells=True)['result'];d=r['design']
runs=loadmat(folder/'data/feedforward_ablation_trials.mat',simplify_cells=True)
runs={k:v for k,v in runs.items() if not k.startswith('__')}
plt.rcParams.update({'font.family':'serif','font.size':12,'pdf.fonttype':42})
style=[('_with_ff','#1766a6','-','With feedforward'),('_without_ff','#777777','--','Without feedforward')]
th=np.linspace(min(z['X'][:,6].min() for z in runs.values())-.025,max(z['X'][:,6].max() for z in runs.values())+.025,400)
for col,scale,label,stem in [(8,100,r'$r$ (cm)','feedforward_theta_r'),(2,1,r'$\sigma_3$ (rad/s)','feedforward_theta_sigma3')]:
 fig,axes=plt.subplots(1,2,figsize=(11,4.5),layout='constrained')
 for ax,name,title in zip(axes,['four','five'],['(a) Four gains','(b) Five gains']):
  for suffix,color,ls,labelrun in style:
   Z=runs[name+suffix]['X'];ax.plot(np.rad2deg(Z[:,6]),scale*Z[:,col],ls,color=color,lw=1.7,label=labelrun)
   ax.plot(np.rad2deg(Z[-1,6]),scale*Z[-1,col],'s',color=color,mfc='white',ms=5)
  ref=(d['a']-d['b']*d['kappa'])*th+d['b']*r['C0'] if col==8 else r['C0']-d['kappa']*th
  ax.plot(np.rad2deg(th),scale*ref,'-.',color='#0d733b',lw=1.2,label='Design equilibrium / invariant intersection')
  ax.set_xlabel(r'$\theta$ (deg)');ax.set_ylabel(label);ax.set_title(title,fontsize=12);ax.grid(alpha=.2)
 axes[0].legend(loc='upper left',frameon=False,fontsize=8)
 for ext in ['pdf','png']:fig.savefig(folder/f'figures/{stem}.{ext}',dpi=180)
 plt.close(fig)
for variable,stem,ylabel in [('lean','feedforward_lean',r'$\theta$ (deg)'),('force','feedforward_force',r'$F$ (N)')]:
 fig,axes=plt.subplots(2,2,figsize=(11,7),layout='constrained')
 for row,name in enumerate(['four','five']):
  for column,end in enumerate([60,5 if variable=='lean' else 1]):
   ax=axes[row,column]
   for suffix,color,ls,labelrun in style:
    z=runs[name+suffix];Y=np.rad2deg(z['X'][:,6]) if variable=='lean' else z['U'][:,0]
    ax.plot(z['t'],Y,ls,color=color,lw=1.7,label=labelrun)
   ax.set_xlim(0,end);ax.set_xlabel('Time (s)');ax.set_ylabel(ylabel);ax.set_title(f'{4+row} gains: '+('full simulation' if column==0 else 'initial response'),fontsize=12);ax.grid(alpha=.2)
 axes[0,0].legend(loc='upper right',frameon=False,fontsize=10)
 for ext in ['pdf','png']:fig.savefig(folder/f'figures/{stem}.{ext}',dpi=180)
 plt.close(fig)
print('Saved all feedforward ablation plots.',flush=True)
