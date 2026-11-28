from pathlib import Path
import csv
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
OUT = HERE / 'figures'
plt.rcParams.update({'font.family':'DejaVu Sans','font.size':10,'axes.spines.top':False,
                     'axes.spines.right':False,'figure.dpi':160,'savefig.bbox':'tight'})
blue, yellow, teal, red = '#28649A', '#C99A18', '#008779', '#B94D4C'
R=.253; mr=2.3; mp=2.799; mw=2.436; h=.025; grav=9.81
JW1=.09099921839; JPz=.01118711607; JR=.0517629; JW2=.04591427768
JPx=.01290418213; JPy=.02090219895
c=JPz+JR+JW2; V=1.2/R; kappa=JW1*V/c
Gl=grav*(R*(mp+mw)+h*mp); L=JW1+R**2*(mp+mw)+R*h*mp
GT=Gl+R*mr*grav; H=L+R**2*mr
KT=JPz+JR+JW2-JPy-mp*h*h-R*mp*h-H
C0=kappa*np.deg2rad(1.5)

# Analytical geometry only: these are not simulated vehicle trajectories.
theta=np.deg2rad(np.linspace(-5,5,140)); sig=np.linspace(-.6,.6,140)
th,ss=np.meshgrid(theta,sig)
rod=(GT*th+H*V*ss)/(grav*mr)
fig=plt.figure(figsize=(8,5.2)); ax=fig.add_subplot(111,projection='3d')
ax.plot_surface(np.rad2deg(th),rod*100,ss,color=blue,alpha=.25,rstride=6,cstride=6)
rr,tt=np.meshgrid(np.linspace(-12,12,18),theta[::8])
ax.plot_surface(np.rad2deg(tt),rr,C0-kappa*tt,color=yellow,alpha=.35)
line_s=C0-kappa*theta; line_r=(GT*theta+H*V*line_s)/(grav*mr)
ax.plot(np.rad2deg(theta),100*line_r,line_s,color=teal,lw=2.7,label='Equilibrium / invariant intersection')
re=H*V*C0/(grav*mr)
ax.scatter([0],[100*re],[C0],s=65,color='black',marker='D',label='Selected upright turning target')
ax.set(xlabel='Lean theta (deg)',ylabel='Rod r (cm)',zlabel='')
ax.view_init(23,-55)
fig.subplots_adjust(left=.02,right=.83,bottom=.12,top=.90)
fig.text(.84,.46,'Yaw pseudovelocity sigma3 (rad/s)',rotation=90,va='center',fontsize=9)
ax.legend(loc='upper left',fontsize=8); fig.savefig(OUT/'geometry.png',pad_inches=.22); plt.close(fig)

fig,ax=plt.subplots(figsize=(7.2,3.8))
s=np.linspace(-.5,.5,200)
cr=V*(grav*L-R*Gl)/(grav**2*mr); ct=-R*V/grav
ax.plot(s,np.rad2deg(ct*s),color=red,lw=2.4,label='Zero-force equilibrium tangent')
ax.plot(s,np.rad2deg((C0-s)/kappa),color=yellow,lw=2.4,label='Initial-condition plane (projection)')
ax.axhline(0,color='0.3',ls=':',label='Requested zero lean')
ax.scatter([C0],[0],marker='D',color='black',zorder=5)
ax.set(xlabel='Yaw pseudovelocity sigma3 (rad/s)',ylabel='Lean theta (deg)',ylim=(-7,7))
ax.grid(alpha=.2); ax.legend(fontsize=9); fig.tight_layout(); fig.savefig(OUT/'plane_projection.png'); plt.close(fig)

def rows(path):
    with open(ROOT/path) as f: return list(csv.DictReader(f))
a=rows(Path('MATLAB/Full/results/full_model_manifold_control_study/simulation_summary.csv'))
x=np.array([float(z['speed_m_s']) for z in a])
fig,axes=plt.subplots(1,2,figsize=(7.2,3.2))
axes[0].plot(x,[float(z['first_theta_peak_deg']) for z in a],'o-',color=blue,label='First lean peak')
axes[0].plot(x,[float(z['final_theta_deg']) for z in a],'s--',color=teal,label='Lean at 5 s')
axes[0].axhline(1,color='0.5',ls=':',label='Initial lean')
axes[0].set(xlabel='Nominal speed (m/s)',ylabel='Lean (deg)'); axes[0].legend(fontsize=8)
axes[1].plot(x,[100*float(z['max_abs_rod_m']) for z in a],'o-',color=blue,label='Peak absolute rod position')
b=rows(Path('MATLAB/Full/results/full_model_manifold_control_study/manifold_operating_points.csv'))
axes[1].plot(x,[100*float(z['rod_position_m']) for z in b],'s--',color=teal,label='Selected target rod position')
axes[1].set(xlabel='Nominal speed (m/s)',ylabel='Rod displacement (cm)'); axes[1].legend(fontsize=8)
for ax in axes: ax.grid(alpha=.2)
fig.tight_layout(); fig.savefig(OUT/'speed_study.png'); plt.close(fig)

fig,axes=plt.subplots(1,2,figsize=(7.2,3.3))
data=[]
for sub,name,candidate in [('controller_gain_scan_theta_only_ff','Current-state force FF',3024),('controller_gain_scan_rod0','Intersection feedback',1718)]:
    key='state_ff' if candidate==3024 else 'intersection'
    records=rows(Path('MATLAB/Full/results')/sub/(key+'_validation.csv'))
    baseline=records[0]; best=next(z for z in records if int(z['candidate'])==candidate)
    data.append((name,baseline,best))
for i,(name,a,b) in enumerate(data):
    axes[0].bar(i-.18,float(a['peak_lean_deg']),.34,color='0.7',label='Before tuning' if i==0 else None)
    axes[0].bar(i+.18,float(b['peak_lean_deg']),.34,color=blue,label='After tuning' if i==0 else None)
    axes[1].bar(i-.18,float(a['peak_force_N']),.34,color='0.7')
    axes[1].bar(i+.18,float(b['peak_force_N']),.34,color=blue)
for ax in axes:
    ax.set_xticks([0,1],['Force FF\nzero initial yaw','Intersection\ninitial yaw 0.05 rad/s']); ax.grid(axis='y',alpha=.2); ax.set_axisbelow(True)
axes[0].set_ylabel('Peak absolute lean (deg)'); axes[0].legend(fontsize=8)
axes[1].set_ylabel('Peak absolute force (N)')
fig.tight_layout(); fig.savefig(OUT/'gain_study.png'); plt.close(fig)
print('Generated four figures from analytical formulas and archived CSV records.')
