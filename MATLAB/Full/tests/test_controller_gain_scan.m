function test_controller_gain_scan
% Check reproducible local bounds and replay through the production studies.
root=fileparts(fileparts(mfilename('fullpath')));addpath(root);
o=struct('grid_levels',[3 3 3 3],'relative_range',.1,'duration',30,'validation_duration',30, ...
 'sample_time',.05,'show_figures',false);
evalc('r=run_study(''controller_gain_scan'',o);');
assert(abs(theta_overshoot([1.5 3 2])-1.5)<1e-12);
assert(abs(theta_overshoot([1.5 -3 0])-1.5)<1e-12);
assert(abs(theta_overshoot([1.5 10 20])-18.5)<1e-12);
assert(theta_overshoot([1.5 1 0])==0);
for name={'intersection','state_ff'}
 item=r.controllers.(name{1});
 assert(height(item.summary)==prod(o.grid_levels));
 expected=item.summary.completed & item.summary.settled & item.summary.saturation_fraction==0;
 assert(isequal(item.summary.eligible,expected));
 assert(all(item.factors(:,:,1)==1,'all'));
 assert(size(unique(item.coordinates,'rows'),1)==prod(o.grid_levels));
 assert(all(abs(item.coordinates(1,:)-1)<1e-12));
 if strcmp(name{1},'intersection'),assert(all(item.factors(:,5:7,:)==1,'all'));end
 assert(all(item.factors>=1-r.options.relative_range-1e-12,'all'));
 assert(all(item.factors<=1+r.options.relative_range+1e-12,'all'));
 cfg=item.replay_config;cfg.show_figures=false;
 if strcmp(name{1},'intersection')
  evalc('replay=run_study(''intersection_manifold'',cfg);');
  K=replay.design.C;run=replay.runs.intersection;
 else
  evalc('replay=run_study(''feedforward_comparison'',cfg);');
  K=replay.design.ell;run=replay.runs.state;
 end
 assert(norm(K-item.best.gain,'fro')<1e-12);
 assert(isequal(size(run.X),size(item.best.run.X)));
 assert(norm(run.X-item.best.run.X,inf)<1e-7);
 if item.best.accepted
  assert(item.best.metrics.overshoot_deg<=item.baseline.metrics.overshoot_deg+1e-8);
 end
end
assert(~r.options.save_results&&~r.options.save_figures);
figs=plot_controller_gain_heatmaps(r,false);
assert(numel(figs)==2);
for j=1:2
 tiles=findall(figs(j),'Type','image');assert(numel(tiles)==9);
 for k=1:9,assert(isequal(size(tiles(k).CData),[3 3]));end
end
close(figs);
fprintf('PASS: theta-only objective, four-gain grid, heatmap cells, and production replay.\n');
end
