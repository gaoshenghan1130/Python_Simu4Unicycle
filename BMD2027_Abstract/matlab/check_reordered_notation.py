"""Read-only check of the paper's reordered notation against saved model.
Does not edit the manuscript, gains, figures, or existing simulation files.
"""
from pathlib import Path
import json
import numpy as np
import sympy as sp
from scipy.io import loadmat
folder=Path(__file__).resolve().parents[1]
r=loadmat(folder/'data/five_gain_feedforward_final.mat',simplify_cells=True)['result'];d=r['design'];p=d['p'];om=d['V']
# Existing code order: [sigma_theta,sigma_r,r,theta,sigma_psi].
# New manuscript order: [sigma_theta,sigma_r,sigma_psi,theta,r].
perm=[0,1,4,3,2];P=np.eye(5)[perm]
Aref=P@d['Alat']@P.T;Bref=P@d['Blat']
D=p['JPx']+p['JR']+p['JW2']+p['mp']*(p['R']+p['h'])**2+p['mw']*p['R']**2
a=(p['JW1']+(p['mp']+p['mw'])*p['R']**2+p['mp']*p['R']*p['h'])/D
b=(p['mp']*p['g']*(p['R']+p['h'])+p['mw']*p['g']*p['R'])/D
c=-p['mr']*p['g']/D;dd=p['R']/D;k=p['JW1']/(p['JPz']+p['JR']+p['JW2'])
A=np.array([[0,0,a*om,b,c],[0,0,-p['R']*om,-p['g'],0],[-k*om,0,0,0,0],[1,0,0,0,0],[p['R'],1,0,0,0]])
B=np.array([dd,1/p['mr'],0,0,0.])
assert np.max(abs(A-Aref))<1e-10 and np.max(abs(B-Bref))<1e-10
alpha=-(a+p['mr']*p['R']*dd)*om/c
alpha_printed=-(a+p['mr']*p['R']*dd)/c
beta=-(b+p['mr']*p['g']*dd)/c
assert abs(alpha-d['b'])<1e-12 and abs(beta-d['a'])<1e-12
w=np.array([0,0,1,k*om,0.]);f=np.array([0,0,p['mr']*p['R']*om,p['mr']*p['g'],0.])
v=np.array([0,0,-k*om,1,beta-alpha*k*om])
vbad=np.array([0,0,-k*om,1,beta-alpha_printed*k*om])
assert np.max(abs(w@A))<1e-10 and abs(w@B)<1e-10
assert np.max(abs((A+np.outer(B,f))@v))<1e-10 and abs(w@v)<1e-10
C0=r['C0'];xe=np.array([0,0,C0,0,alpha*C0]);Fe=p['mr']*p['R']*om*C0
assert np.max(abs(A@xe+B*Fe))<1e-10
badxe=np.array([0,0,C0,0,alpha_printed*C0])
# Verify gain reindexing, including the affine target offset.
gold=np.asarray(d['gains']);gnew=gold[perm]
rng=np.random.default_rng(314)
force_error=0.
for _ in range(20):
 x=rng.normal(size=5)*.1
 oldforce=d['f']@x-gold@(x-r['xe'])
 newforce=f@(P@x)-gnew@(P@x-xe)
 force_error=max(force_error,abs(oldforce-newforce))
assert force_error<1e-10
# Symbolic elimination independently shows the missing omega.
aa,bb,cc,di,mr,R,omS,g,th,si,rr=sp.symbols('a b c d m_r R omega g theta sigma_psi r',nonzero=True)
residual=sp.expand(aa*omS*si+bb*th+cc*rr+di*mr*(R*omS*si+g*th))
req=sp.solve(residual,rr)[0]
assert sp.simplify(sp.diff(req,si)+(aa+di*mr*R)*omS/cc)==0
assert sp.simplify(sp.diff(req,th)+(bb+di*mr*g)/cc)==0
out=dict(state_order=['sigma_theta','sigma_r','sigma_psi','theta','r'],omega=float(om),Delta=float(D),coefficients=dict(a=a,b=b,c=c,d=dd,kappa=k),matrix_error=float(np.max(abs(A-Aref))),input_matrix_error=float(np.max(abs(B-Bref))),alpha_printed=alpha_printed,alpha_correct=alpha,beta_correct=beta,correct_target=xe.tolist(),printed_alpha_target=badxe.tolist(),correct_target_balance_residual=float(np.max(abs(A@xe+B*Fe))),printed_alpha_target_balance_residual=float(np.max(abs(A@badxe+B*Fe))),correct_tangent_residual=float(np.max(abs((A+np.outer(B,f))@v))),printed_alpha_tangent_residual=float(np.max(abs((A+np.outer(B,f))@vbad))),new_gain_order=gnew.tolist(),gain_permutation_force_error=float(force_error),symbolic_equilibrium=str(req))
(folder/'data/reordered_notation_check.json').write_text(json.dumps(out,indent=2))
print(json.dumps(out,indent=2))
