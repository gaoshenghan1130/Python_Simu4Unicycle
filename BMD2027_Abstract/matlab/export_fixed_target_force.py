"""Plot saved nonlinear control forces; no simulation is rerun."""
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from scipy.io import loadmat

def export_force(folder,original,fixed):
    plt.rcParams.update({'font.family':'serif','font.size':12,'pdf.fonttype':42})
    fig,axes=plt.subplots(1,2,figsize=(11,4.5),layout='constrained')
    for ax,end,title in zip(axes,[60,1],['(a) Full simulation','(b) Startup transient']):
        for run,color,label in [(original,'#800f40','Moving target (original)'),
                                (fixed,'#1766a6','Fixed target (retuned)')]:
            ax.plot(run['t'],run['U'][:,0],color=color,lw=1.7,label=label)
        ax.set_xlim(0,end);ax.set_xlabel('Time (s)');ax.set_ylabel(r'$F$ (N)')
        ax.set_title(title,fontsize=12);ax.grid(alpha=.2)
    handles,labels=axes[0].get_legend_handles_labels()
    fig.legend(handles,labels,loc='outside upper center',ncol=2,frameon=False)
    for ext in ['png','pdf']:
        fig.savefig(folder/f'figures/fixed_target_force.{ext}',dpi=180)
    plt.close(fig)

if __name__=='__main__':
    folder=Path(__file__).resolve().parents[1]
    original=loadmat(folder/'data/results.mat',simplify_cells=True)['result']['runs'][0]
    tuned=folder/'data/fixed_target_tuned.mat'
    if tuned.exists():
        fixed=loadmat(tuned,simplify_cells=True)['run']
    else:
        fixed=loadmat(folder/'data/fixed_target_trial_python.mat',simplify_cells=True)['trial']['runs'][2]
    export_force(folder,original,fixed)
    print('Saved fixed_target_force.png and .pdf')
