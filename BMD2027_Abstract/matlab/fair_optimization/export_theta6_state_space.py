"""State-space views near the origin for the 6-degree initial-lean trials."""
from pathlib import Path
from scipy.io import loadmat
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
folder=Path(__file__).resolve().parents[2]
s=loadmat(folder/'data/aggressive_initial_lean_trials.mat',simplify_cells=True)
r=loadmat(folder/'data/results.mat',simplify_cells=True)['result'];d=r['design']
q=s['five_ff_theta6'];C=q['C0'];re=q['r_e'];se=q['sigma3_e']
plt.rcParams.update({'font.family':'serif','font.size':12,'pdf.fonttype':42})
styles=[('_ff','#1766a6','-','With feedforward'),('_noff','#777777','--','Without feedforward')]
for col,scale,ylabel,ylim,stem in [(8,100,r'$r$ (cm)',(-30,70),'theta6_state_theta_r_zoom'),(2,1,r'$\sigma_3$ (rad/s)',(-1.5,2),'theta6_state_theta_sigma3_zoom')]:
 fig,axes=plt.subplots(1,2,figsize=(11,4.8),layout='constrained',sharex=True,sharey=True)
 th=np.deg2rad(np.linspace(-20,40,400))
 for ax,name,title in zip(axes,['four','five'],['(a) Four gains','(b) Five gains']):
  for suffix,color,ls,label in styles:
   z=s[name+suffix+'_theta6'];X=z['X']
   ax.plot(np.rad2deg(X[:,6]),scale*X[:,col],ls,color=color,lw=1.7,label=label)
   ax.plot(np.rad2deg(X[-1,6]),scale*X[-1,col],marker='s',color=color,mfc='white',ms=6,clip_on=True)
  ref=(d['a']-d['b']*d['kappa'])*th+d['b']*C if col==8 else C-d['kappa']*th
  ax.plot(np.rad2deg(th),scale*ref,'-.',color='#0d733b',lw=1.3,label='Equilibrium / invariant intersection')
  target=re if col==8 else se
  ax.plot(0,scale*target,'*',color='black',mfc='#ffbd35',ms=12,label='Fixed linear target')
  ax.axvline(0,color='black',alpha=.2,lw=.7);ax.axhline(0,color='black',alpha=.2,lw=.7)
  ax.set_xlim(-20,40);ax.set_ylim(*ylim);ax.set_xlabel(r'$\theta$ (deg)');ax.set_ylabel(ylabel)
  ax.set_title(title,fontsize=12);ax.grid(alpha=.2)
  inset=ax.inset_axes([.59,.61,.37,.34])
  for suffix,color,ls,label in styles:
   Z=s[name+suffix+'_theta6']['X']
   inset.plot(np.rad2deg(Z[:,6]),scale*Z[:,col],ls,color=color,lw=1.)
  inset.plot(np.rad2deg(th),scale*ref,'-.',color='#0d733b',lw=.9)
  inset.plot(0,scale*target,'*',color='black',mfc='#ffbd35',ms=7)
  inset.set_xlim(-3,3)
  inset.set_ylim((2,8) if col==8 else (.2,.6))
  inset.set_title('Near target',fontsize=9);inset.tick_params(labelsize=8);inset.grid(alpha=.2)

 axes[0].legend(loc='upper left',frameon=False,fontsize=9)
 for ext in ['png','pdf']:fig.savefig(folder/f'figures/{stem}.{ext}',dpi=180,bbox_inches='tight',pad_inches=.1)
 plt.close(fig)
# Optional error-coordinate view: the fixed target is exactly the origin.
fig,axes=plt.subplots(1,2,figsize=(11,4.8),layout='constrained')
for ax,col,scale,target,ylabel in [(axes[0],8,100,re,r'$r-r_e$ (cm)'),(axes[1],2,1,se,r'$\sigma_3-\sigma_{3,e}$ (rad/s)')]:
 for name,color in [('four','#777777'),('five','#1766a6')]:
  for suffix,ls in [('_ff','-'),('_noff','--')]:
   X=s[name+suffix+'_theta6']['X'];ax.plot(np.rad2deg(X[:,6]),scale*(X[:,col]-target),ls,color=color,lw=1.5,label=f'{4 if name=="four" else 5} gains, '+('FF on' if suffix=='_ff' else 'FF off'))
 th=np.deg2rad(np.linspace(-20,40,400));ref=(d['a']-d['b']*d['kappa'])*th if col==8 else -d['kappa']*th
 ax.plot(np.rad2deg(th),scale*ref,'-.',color='#0d733b',lw=1.2,label='Design intersection')
 ax.plot(0,0,'k*',ms=10);ax.axvline(0,color='black',alpha=.2,lw=.7);ax.axhline(0,color='black',alpha=.2,lw=.7)
 ax.set_xlim(-20,40);ax.set_ylim((-35,65) if col==8 else (-1.8,1.6));ax.set_xlabel(r'$\theta-\theta_e$ (deg)');ax.set_ylabel(ylabel);ax.grid(alpha=.2)
axes[0].legend(loc='upper left',frameon=False,fontsize=9)
for ext in ['png','pdf']:fig.savefig(folder/f'figures/theta6_state_error_zoom.{ext}',dpi=180,bbox_inches='tight',pad_inches=.1)
plt.close(fig)
print('Saved state-space and target-error zooms for theta0=6deg.')
