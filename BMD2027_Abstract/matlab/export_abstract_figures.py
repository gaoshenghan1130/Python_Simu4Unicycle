"""Rebuild the abstract figures without MATLAB from the selected five-gain/feedforward run.

Requires numpy, scipy, matplotlib. Does not rerun or alter nonlinear data.
The companion .m file provides the native MATLAB workflow.
"""
from pathlib import Path
import json
import numpy as np
from scipy.io import loadmat
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

folder = Path(__file__).resolve().parents[1]
r=loadmat(folder/'data/five_gain_feedforward_final.mat',simplify_cells=True)['result']
d=r['design'];run=r['runs']
if isinstance(run,list):run=run[0]
ell=np.asarray(d['gains']).reshape(5)
Kfixed=ell-d['f']
order = [0, 1, 3, 2, 4]
A = d['Alat'][np.ix_(order, order)]; B = d['Blat'][order]
K = Kfixed[order]; w = d['w'][order]
alpha, beta, kappa, C = d['a'], d['b'], d['kappa'], r['C0']
Ac = A-np.outer(B, K)
poles = np.linalg.eigvals(Ac)
assert np.sum(poles.real < -1e-8) == 4 and np.min(np.abs(poles)) < 1e-8
v0=np.linalg.svd(Ac)[2][-1];v0=v0/(w@v0)
tangent = np.array([0, 0, 1, alpha-beta*kappa, -kappa])
xe = r['xe'][order]
x0 = r['initial_state'][d['idx'].astype(int)-1][order]
assert np.linalg.norm(w@A, np.inf) < 1e-9 and abs(w@B) < 1e-9
assert np.linalg.norm(Ac@v0, np.inf) < 1e-8 and abs(w@v0-1) < 1e-10
assert abs(w@tangent) < 1e-10
f = d['f'][order]
assert np.linalg.norm((A+np.outer(B,f))@tangent, np.inf) < 1e-8
assert np.linalg.norm(A@xe+B*r['Fe'], np.inf) < 1e-8
assert abs(A[1, 2]+d['p']['g']) < 1e-9 and abs(A[1, 3]) < 1e-9
X = run['X'][:, d['idx'].astype(int)-1][:, order]
Xsaved=run['X'][:,d['idx'].astype(int)-1]
expected=Xsaved@d['f']-(Xsaved-r['xe'])@ell
assert np.max(np.abs(expected-run['U'][:,0]))<1e-8
geometry = dict(controller='Five-gain fixed target with current-state feedforward',state_order='sigma1,sigmar,theta,r,sigma3', alpha=alpha,
 beta=beta, kappa=kappa, C0=C, ell=ell.tolist(),
 closed_loop_poles=[dict(real=p.real,imag=p.imag) for p in np.linalg.eigvals(Ac)],
 zero_eigenvector=v0.tolist(), w_dot_zero_eigenvector=float(w@v0),
 intersection_tangent=tangent.tolist(), nonlinear_final_C=float(X[-1]@w),
 linear_target=xe.tolist(), nonlinear_terminal_state=X[-1].tolist())
(folder/'data/geometry.json').write_text(json.dumps(geometry, indent=2)+'\n')
plt.rcParams.update({'font.family':'serif','font.size':11,'pdf.fonttype':42})
fig,axes=plt.subplots(1,2,figsize=(10.8,3.8),layout='constrained')
th=np.linspace(X[:,2].min()-.025,X[:,2].max()+.025,300)
for j,ax in enumerate(axes):
 col,scale=(3,100) if j==0 else (4,1)
 ref=(alpha-beta*kappa)*th+beta*C if j==0 else C-kappa*th
 hi,=ax.plot(np.rad2deg(th),scale*ref,'-.',color='#0d733b',lw=1.5)
 hn,=ax.plot(np.rad2deg(X[:,2]),scale*X[:,col],color='#1766a6',lw=1.7)
 ax.plot(np.rad2deg(x0[2]),scale*x0[col],'ko',ms=5)
 ax.plot(np.rad2deg(X[-1,2]),scale*X[-1,col],marker='s',color='#1766a6',mfc='white',ms=5)
 ax.set_xlabel(r'$\theta$ (deg)');ax.set_ylabel(r'$r$ (cm)' if j==0 else r'$\sigma_3$ (rad/s)')
 ax.set_title('(a) Lean and mass displacement' if j==0 else '(b) Lean and yaw rate',fontsize=12)
 ax.grid(alpha=.2)
fig.legend([hn,hi],['Nonlinear trajectory','Equilibrium / invariant intersection'],
           loc='outside lower center',ncol=2,frameon=False,fontsize=10)
for suffix in ['pdf','png']:
 fig.savefig(folder/f'figures/lateral_state_projections.{suffix}',dpi=180,bbox_inches='tight',pad_inches=.1)
plt.close(fig)
print(json.dumps(geometry,indent=2))
