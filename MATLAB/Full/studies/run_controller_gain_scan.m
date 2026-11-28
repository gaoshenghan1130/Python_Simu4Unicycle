function report = run_controller_gain_scan(options)
%RUN_CONTROLLER_GAIN_SCAN Local gain search in the nonlinear full model.
% Perturb the actual feedback matrices, keeping feedforward and targets fixed.
% Default: 11x11x5x5 grid/controller including the original gain; no files saved.
if nargin<1,options=struct();end
base=struct('grid_levels',[11 11 5 5],'relative_range',.3, ...
 'controllers',{{'intersection','state_ff'}}, ...
 'duration',20,'validation_duration',20,'sample_time',.02, ...
 'max_step',.05,'tail_lean_tolerance_deg',.01,'tail_lean_rate_tolerance_deg_s',.01, ...
 'common',struct(),'intersection',struct(),'state_ff',struct(), ...
 'show_figures',true,'save_results',false,'save_figures',false,'output_dir','');
assert(isstruct(options)&&isscalar(options),'Pass one options struct.');
fields=fieldnames(options);
for j=1:numel(fields),assert(isfield(base,fields{j}),'Unknown option: %s',fields{j});end
fields=fieldnames(base);
for j=1:numel(fields),if ~isfield(options,fields{j}),options.(fields{j})=base.(fields{j});end,end
validateattributes(options.grid_levels,{'numeric'},{'vector','numel',4,'integer','>=',3});
assert(all(mod(options.grid_levels,2)==1),'Use odd grid sizes so each axis includes the original gain.');
validateattributes(options.relative_range,{'numeric'},{'scalar','positive','<',1});
for field={'duration','validation_duration','sample_time','max_step', ...
 'tail_lean_tolerance_deg','tail_lean_rate_tolerance_deg_s'}
 validateattributes(options.(field{1}),{'numeric'},{'scalar','real','finite','positive'});
end
assert(options.validation_duration>=options.duration,'Validation must be at least as long as the scan.');
root=fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(root,'analysis','gain_scan'));
[coordinates,grid_axes]=sample_grid(options);
count=size(coordinates,1);
controllers=cellstr(string(options.controllers));
controllers=controllers(:)';
assert(~isempty(controllers)&&numel(unique(controllers))==numel(controllers) ...
 &&all(ismember(controllers,{'intersection','state_ff'})), ...
 'controllers must select intersection and/or state_ff without duplicates.');
report=struct('options',options,'controllers',struct(),'figures',gobjects(0));
for c=1:numel(controllers)
 mode=controllers{c};cfg=merge(struct('rod0',0,'yaw_rate0',0),merge(options.common,options.(mode)));
 cfg.show_figures=false;cfg.save_figures=false;cfg.save_data=false;cfg.duration=.001;
 if strcmp(mode,'intersection')
  evalc('setup=run_intersection_sliding_study(cfg);');
  K0=setup.design.C;
 else
  evalc('setup=run_feedforward_comparison(cfg);');
  K0=setup.design.ell;
 end
 assert(strcmp(setup.config.plant,'full'),'This scanner evaluates the nonlinear full model only.');
 assert(setup.design.p.BP==0,'The gain scan assumes B_p=0.');
 factors=ones([size(K0) count]);
 for n=1:count
  factors(:,1:4,n)=repmat(coordinates(n,:),size(K0,1),1);
 end
 rows=cell(count,1);
 fprintf('\n%s: %d points, four gain coordinates within +/-%.0f%%.\n', ...
  mode,count,100*options.relative_range);
 timer=tic;
 for n=1:count
  K=K0.*factors(:,:,n);
  [~,row]=simulate_controller_gain(mode,setup.design,setup.config, ...
   setup.initial_state,K,options.duration,options);
  row.candidate=n;row.gain_distance=norm(K-K0,'fro')/norm(K0,'fro');
  rows{n}=row;
  if n==1||mod(n,100)==0||n==count
   fprintf('  %3d/%d | %.1f s | overshoot %.4g deg | completed %d\n', ...
    n,count,toc(timer),row.overshoot_deg,row.completed);
  end
 end
 summary=struct2table([rows{:}]);
 for k=1:4,summary.(sprintf('alpha%d',k))=coordinates(:,k);end
 for k=1:numel(K0)
  [i,j]=ind2sub(size(K0),k);
  summary.(sprintf('scale_%d_%d',i,j))=reshape(factors(i,j,:),[],1);
  summary.(sprintf('gain_%d_%d',i,j))=K0(i,j)*reshape(factors(i,j,:),[],1);
 end
 % Theta overshoot is the only performance objective. Other states and
 % input peaks do not impose relative-to-baseline performance constraints.
 eligible=summary.completed & summary.settled & summary.saturation_fraction==0;
 summary.eligible=eligible;
 shortlist=find(eligible);
 if isempty(shortlist)
  warning('gain_scan:NoEligible','%s: no candidate met the scan acceptance criteria.',mode);
 else
  ranking=sortrows([summary.overshoot_deg(shortlist),shortlist],[1 2]);
  shortlist=ranking(1:min(5,size(ranking,1)),2);
 end
 % Recheck the best five using tighter integration over the validation horizon.
 % Keep the original gain as fallback, even when no new point is acceptable.
 strict=options;strict.max_step=min(.01,options.max_step);strict.strict=true;
 [base_run,base_row]=simulate_controller_gain(mode,setup.design,setup.config, ...
  setup.initial_state,K0,options.validation_duration,strict);
 best_id=1;best_run=base_run;best_row=base_row;validated=false(count,1);
 accepted=false(count,1);validation_rows=cell(0,1);
 for id=unique([1;shortlist],'stable')'
  if id==1,rr=base_run;mm=base_row;
  else
   [rr,mm]=simulate_controller_gain(mode,setup.design,setup.config, ...
    setup.initial_state,K0.*factors(:,:,id),options.validation_duration,strict);
  end
  good=mm.completed&&mm.settled&&mm.saturation_fraction==0;
  validated(id)=true;accepted(id)=good;
  mm.candidate=id;mm.accepted=good;validation_rows{end+1}=mm; %#ok<AGROW>
  if good&&(~accepted(best_id)||mm.overshoot_deg<best_row.overshoot_deg-1e-8)
   best_id=id;best_run=rr;best_row=mm;
  end
 end
 summary.validated=validated;summary.validation_accepted=accepted;
 best_K=K0.*factors(:,:,best_id);
 replay=setup.config;
 for name={'plant','comparison','include_intersection','controller_kind'}
  if isfield(replay,name{1}),replay=rmfield(replay,name{1});end
 end
 replay.duration=options.validation_duration;replay.sample_time=options.sample_time;replay.show_figures=true;
 if strcmp(mode,'intersection'),replay.curve_gain=best_K;
 else,replay.balance_gain=best_K;end
 item=struct('baseline_gain',K0,'factors',factors,'coordinates',coordinates, ...
  'grid_axes',{grid_axes},'summary',summary, ...
  'validation',struct2table([validation_rows{:}]), ...
  'baseline',struct('run',base_run,'metrics',base_row), ...
  'best',struct('candidate',best_id,'gain',best_K,'run',best_run, ...
   'metrics',best_row,'accepted',accepted(best_id)), ...
  'design',setup.design,'replay_config',replay);
 report.controllers.(mode)=item;
 fprintf('%s validated best: #%d, overshoot %.5g -> %.5g deg; final lean %.5g -> %.5g deg.\n', ...
  mode,best_id,base_row.overshoot_deg,best_row.overshoot_deg,base_row.final_lean_deg,best_row.final_lean_deg);
 disp(best_K);
 if options.save_results
  checkpoint_dir=options.output_dir;
  if isempty(checkpoint_dir),checkpoint_dir=fullfile(root,'results','controller_gain_scan');end
  if ~isfolder(checkpoint_dir),mkdir(checkpoint_dir);end
  partial=rmfield(report,'figures');save(fullfile(checkpoint_dir,'partial_scan.mat'),'partial');
 end
 % Only baseline/finalist trajectories are returned. All tested gains and
 % their metrics remain reproducible from factors and the baseline matrix.
end
if options.show_figures||options.save_figures
 report.figures=[plot_controller_gain_heatmaps(report,options.show_figures) ...
  plot_controller_gain_scan(report,options.show_figures)];
end
if options.save_results||options.save_figures
 out=options.output_dir;
 if isempty(out),out=fullfile(root,'results','controller_gain_scan');end
 if ~isfolder(out),mkdir(out);end
 if options.save_results
  data=rmfield(report,'figures');save(fullfile(out,'scan.mat'),'data');
  for c=1:numel(controllers)
   item=report.controllers.(controllers{c});
   writetable(item.summary,fullfile(out,[controllers{c} '_scan.csv']));
   writetable(item.validation,fullfile(out,[controllers{c} '_validation.csv']));
  end
 end
 if options.save_figures
  names=[strcat('gain_heatmap_',controllers),strcat('gain_scan_',controllers)];
  for c=1:numel(report.figures)
   exportgraphics(report.figures(c),fullfile(out,[names{c} '.png']),'Resolution',160);
  end
 end
end
end
function cfg=merge(a,b)
assert(isstruct(a)&&isscalar(a)&&isstruct(b)&&isscalar(b),'Configuration must be scalar structs.');
cfg=a;fields=fieldnames(b);
for j=1:numel(fields),cfg.(fields{j})=b.(fields{j});end
end
function [coordinates,axes]=sample_grid(o)
axes=cell(1,4);
for j=1:4,axes{j}=linspace(1-o.relative_range,1+o.relative_range,o.grid_levels(j));end
[a,b,c,d]=ndgrid(axes{:});coordinates=[a(:) b(:) c(:) d(:)];
% Evaluate the exact baseline first; coordinate values retain the grid layout.
center=find(all(abs(coordinates-1)<1e-12,2));
order=[center;setdiff((1:size(coordinates,1))',center,'stable')];
coordinates=coordinates(order,:);
end
