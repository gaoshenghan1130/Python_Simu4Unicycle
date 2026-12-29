"""Visualize independently optimized controllers at larger initial leans."""
from pathlib import Path
import json
import numpy as np
from scipy.io import loadmat
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
folder=Path(__file__).resolve().parents[2]
s=loadmat(folder/'data/aggressive_initial_lean_trials.mat',simplify_cells=True)
summary=json.loads((folder/'data/aggressive_initial_lean_metrics.json').read_text())
plt.rcParams.update({'font.family':'serif','font.size':12,'pdf.fonttype':42})
style=[('_ff','#1766a6','-','With feedforward, reoptimized'),('_noff','#777777','--','Without feedforward, reoptimized')]
for angle in [5,6,8]:
 for variable,unit,stem in [('lean',r'$\theta$ (deg)','lean'),('force',r'$F$ (N)','force')]:
  fig,axes=plt.subplots(1,2,figsize=(11,4.6),layout='constrained')
  for ax,name,title in zip(axes,['four','five'],['Four gains','Five gains']):
   for suffix,color,ls,label in style:
    q=s[f'{name}{suffix}_theta{angle}'];y=np.rad2deg(q['X'][:,6]) if variable=='lean' else q['U'][:,0]
    ax.plot(q['t'],y,ls,color=color,lw=1.8,label=label)
    if q['t'][-1]<59.99:ax.plot(q['t'][-1],y[-1],'x',color=color,ms=8,mew=2)
   ax.set_xlim(0,15);ax.set_xlabel('Time (s)');ax.set_ylabel(unit);ax.set_title(f'{title}, initial lean {angle} deg',fontsize=12);ax.grid(alpha=.2)
  axes[0].legend(loc='best',frameon=False,fontsize=9)
  for ext in ['png','pdf']:fig.savefig(folder/f'figures/aggressive_theta{angle}_{stem}.{ext}',dpi=180)
  plt.close(fig)
# Recovery map refers only to the tested grid; no continuous ROA claim.
angles=summary['angles'];names=['four_ff','four_noff','five_ff','five_noff']
labels=['4 gains + FF','4 gains, no FF','5 gains + FF','5 gains, no FF']
arr=np.array([[next(q['near_upright'] for q in summary['results'] if q['controller']==name and q['theta0_deg']==a) for a in angles] for name in names],dtype=int)
from matplotlib.colors import ListedColormap
fig,ax=plt.subplots(figsize=(10,3.8),layout='constrained')
ax.imshow(arr,cmap=ListedColormap(['#f3d4d0','#cce8da']),vmin=0,vmax=1,aspect='auto')
for i in range(4):
 for j in range(len(angles)):ax.text(j,i,'Recovered' if arr[i,j] else 'Stopped',ha='center',va='center',fontsize=9)
ax.set_xticks(range(len(angles)),angles);ax.set_yticks(range(4),labels);ax.set_xlabel('Initial lean (deg)')
ax.set_title('Tested initial conditions; identical gains across angles',fontsize=12)
for ext in ['png','pdf']:fig.savefig(folder/f'figures/aggressive_initial_lean_recovery.{ext}',dpi=180)
plt.close(fig)
