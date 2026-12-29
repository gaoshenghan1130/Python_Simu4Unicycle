"""Five-gain-only FF-on/off plots and observed recovery thresholds."""
from pathlib import Path
import json
import numpy as np
from scipy.io import loadmat
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
folder=Path(__file__).resolve().parents[2]
s=loadmat(folder/'data/aggressive_initial_lean_trials.mat',simplify_cells=True)
r=loadmat(folder/'data/results.mat',simplify_cells=True)['result'];d=r['design']
bound=json.loads((folder/'data/five_gain_recovery_boundary.json').read_text())
styles=[('five_ff','#1766a6','-','With feedforward'),('five_noff','#777777','--','Without feedforward')]
plt.rcParams.update({'font.family':'serif','font.size':12,'pdf.fonttype':42})
for angle in [4,6,8]:
 fig,axes=plt.subplots(1,2,figsize=(11,4.8),layout='constrained')
 q=s[f'five_ff_theta{angle}'];C=q['C0']
 xlim=(-5,20) if angle==4 else (-20,40);th=np.deg2rad(np.linspace(*xlim,400))
 for ax,col,scale,label,ylim in [(axes[0],8,100,r'$r$ (cm)',(-5,25) if angle==4 else (-30,70)),(axes[1],2,1,r'$\sigma_3$ (rad/s)',(-.7,.8) if angle==4 else (-1.5,2))]:
  for name,color,ls,text in styles:
   z=s[f'{name}_theta{angle}'];X=z['X'];ax.plot(np.rad2deg(X[:,6]),scale*X[:,col],ls,color=color,lw=1.8,label=text)
   ax.plot(np.rad2deg(X[-1,6]),scale*X[-1,col],'s',color=color,mfc='white',ms=6)
  ref=(d['a']-d['b']*d['kappa'])*th+d['b']*C if col==8 else C-d['kappa']*th
  ax.plot(np.rad2deg(th),scale*ref,'-.',color='#0d733b',lw=1.3,label='Equilibrium / invariant intersection')
  ax.set_xlim(*xlim);ax.set_ylim(*ylim);ax.set_xlabel(r'$\theta$ (deg)');ax.set_ylabel(label);ax.grid(alpha=.2)
 axes[0].legend(loc='upper left',frameon=False,fontsize=9)
 fig.suptitle(f'Five gains, initial lean {angle} deg',fontsize=13)
 for ext in ['png','pdf']:fig.savefig(folder/f'figures/five_gain_theta{angle}_states.{ext}',dpi=180,bbox_inches='tight',pad_inches=.1)
 plt.close(fig)
for variable,stem,unit in [('lean','five_gain_only_lean',r'$\theta$ (deg)'),('force','five_gain_only_force',r'$F$ (N)')]:
 fig,axes=plt.subplots(1,3,figsize=(13.5,4.1),layout='constrained')
 for ax,angle in zip(axes,[4,6,8]):
  for name,color,ls,text in styles:
   z=s[f'{name}_theta{angle}'];y=np.rad2deg(z['X'][:,6]) if variable=='lean' else z['U'][:,0]
   ax.plot(z['t'],y,ls,color=color,lw=1.7,label=text)
   if variable=='lean' and z['t'][-1]<59.99:ax.plot(z['t'][-1],y[-1],'x',color=color,ms=8,mew=2)
  ax.set_xlim(0,2 if variable=='force' else (5 if angle==4 else 12));ax.set_title(f'Initial lean {angle} deg',fontsize=12);ax.set_xlabel('Time (s)');ax.set_ylabel(unit);ax.grid(alpha=.2)
 axes[0].legend(loc='upper right',frameon=False,fontsize=9)
 for ext in ['png','pdf']:fig.savefig(folder/f'figures/{stem}.{ext}',dpi=180,bbox_inches='tight',pad_inches=.1)
 plt.close(fig)
# Show measured points near the transition for each controller.
fig,axes=plt.subplots(1,2,figsize=(11,4.2),layout='constrained')
for ax,ff,title in zip(axes,[False,True],['Without feedforward','With feedforward']):
 rows=[q for q in bound['results'] if q['feedforward']==ff and q['duration']==60]
 for outcome,color,marker in [(True,'#1766a6','o'),(False,'#b34d39','x')]:
  points=[q for q in rows if q['near_upright']==outcome]
  ax.scatter([q['theta0_deg'] for q in points],[1 if outcome else 0]*len(points),color=color,marker=marker,s=45,label='Recovered' if outcome else 'Tilt guard')
 ax.set_ylim(-.3,1.3);ax.set_yticks([0,1],['Tilt guard','Recovered']);ax.set_xlabel('Initial lean (deg)');ax.set_title(title,fontsize=12);ax.grid(alpha=.2)
axes[0].legend(loc='center left',frameon=False,fontsize=9)
for ext in ['png','pdf']:fig.savefig(folder/f'figures/five_gain_recovery_boundary.{ext}',dpi=180,bbox_inches='tight',pad_inches=.1)
plt.close(fig)
print('Exported five-gain-only comparison plots.')
