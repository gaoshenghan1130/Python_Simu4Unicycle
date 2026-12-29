"""Export only tuned moving-target (blue) and fixed-target (gray) runs."""
from pathlib import Path
from scipy.io import loadmat
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

def export_comparison(folder):
 fixed=loadmat(folder/'data/fixed_target_tuned.mat',simplify_cells=True)['run']
 moving=loadmat(folder/'data/moving_target_tuned.mat',simplify_cells=True)['run']
 series=[(fixed,'#777777','Fixed target'),(moving,'#1766a6','State-dependent target')]
 original=loadmat(folder/'data/results.mat',simplify_cells=True)['result']
 d=original['design'];C0=original['C0']
 th=np.linspace(min(z['X'][:,6].min() for z,_,_ in series)-.025,
                max(z['X'][:,6].max() for z,_,_ in series)+.025,400)
 plt.rcParams.update({'font.family':'serif','font.size':12,'pdf.fonttype':42})
 for col,scale,label,stem in [(8,100,r'$r$ (cm)','moving_target_theta_r'),(2,1,r'$\sigma_3$ (rad/s)','moving_target_theta_sigma3')]:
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
 for ext in ['pdf','png']:fig.savefig(folder/f'figures/moving_target_force.{ext}',dpi=180)
 plt.close(fig)

if __name__=='__main__':export_comparison(Path(__file__).resolve().parents[1])
