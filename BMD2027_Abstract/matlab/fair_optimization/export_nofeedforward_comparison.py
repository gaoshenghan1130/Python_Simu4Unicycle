"""Export all reoptimized FF-on/off controllers at the training lean angle."""
from pathlib import Path
from scipy.io import loadmat,savemat
import json,runpy
here=Path(__file__).resolve().parent;folder=here.parents[1]
withff=loadmat(folder/'data/fair_four_five_trials.mat',simplify_cells=True)
without=loadmat(folder/'data/nofeedforward_four_five_trials.mat',simplify_cells=True)
runs=dict(four_with_ff=withff['four'],four_without_ff=without['four'],five_with_ff=withff['five'],five_without_ff=without['five'])
savemat(folder/'data/feedforward_reoptimized_trials.mat',runs)
# Reuse the same visual conventions as the fixed-gain ablation.
source=(here/'export_feedforward.py').read_text().replace("data/feedforward_ablation_trials.mat","data/feedforward_reoptimized_trials.mat")
source=source.replace("'feedforward_theta_r'","'reoptimized_feedforward_theta_r'").replace("'feedforward_theta_sigma3'","'reoptimized_feedforward_theta_sigma3'").replace("'feedforward_lean'","'reoptimized_feedforward_lean'").replace("'feedforward_force'","'reoptimized_feedforward_force'")
namespace={'__file__':str(here/'export_feedforward.py')};exec(compile(source,str(here/'export_feedforward.py'),'exec'),namespace)
ff=json.loads((folder/'data/fair_four_five_metrics.json').read_text());nf=json.loads((folder/'data/nofeedforward_four_five_metrics.json').read_text())
rows=[]
for n in ['four','five']:
 for label,z in [('with_ff',ff),('without_ff',nf)]:rows.append(dict(controller=n,feedforward=label,cost=z[n]['cost'],gains=z[n]['gains'],metrics=z[n]['metrics']))
(folder/'data/feedforward_reoptimized_metrics.json').write_text(json.dumps(dict(objective=ff['objective'],description='Each architecture independently optimized at initial lean 4deg; same cost and maximum search budget; no force clipping.',results=rows),indent=2))
