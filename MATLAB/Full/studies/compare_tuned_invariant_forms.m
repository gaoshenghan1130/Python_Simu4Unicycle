% Fair comparison on IDENTICAL full-plant trajectories, no controller changes.
% NESTED fits: original three terms versus same three plus independent speed correction.
% Display only, no automatic saving. Reuses a compatible variable_speed_report.
options.theta_values=[4.1 4.2];options.speed=1.2;
options.fit_duration=4;options.plot_duration=4;options.show_figures=true;
if exist('tuned_invariant_compare_options','var')
    fields=fieldnames(tuned_invariant_compare_options);
    for k=1:numel(fields)
        assert(isfield(options,fields{k}),'Unknown comparison option.');
        options.(fields{k})=tuned_invariant_compare_options.(fields{k});
    end
end
% Preserve comparison options across the simulation script's own workspace.
compare_options=options;
full_root=fileparts(fileparts(mfilename('fullpath')));
addpath(full_root,fullfile(full_root,'analysis','invariant_surface'));
compatible=false;
if exist('variable_speed_report','var')
    compatible=isequal(variable_speed_report.options.theta_values,compare_options.theta_values) ...
        &&abs(variable_speed_report.options.speed-compare_options.speed)<1e-12 ...
        &&variable_speed_report.options.forward_duration>=compare_options.fit_duration;
end
if ~compatible
    variable_speed_options=struct('theta_values',compare_options.theta_values,'speed',compare_options.speed, ...
        'run_backward',false,'tune_weights',false,'show_figures',false, ...
        'plot_comparison',false,'plot_state_space',false,'plot_state_history',false);
    run(fullfile(fileparts(mfilename('fullpath')),'run_variable_speed_invariants.m'));
end
options=compare_options;cases=variable_speed_report.cases;
[old_fit,new_fit]=fit_nested_invariant_weights(cases,options.fit_duration);
vis='off';if options.show_figures,vis='on';end
fig=figure('Color','w','Visible',vis,'Position',[40 40 1450 1000],'Name','Three terms versus four terms: nested fit');
N=numel(cases);tl=tiledlayout(fig,3,N,'TileSpacing','compact','Padding','compact');
title(tl,'Nested fit: original three forms unchanged | fourth speed term can have zero weight');
names={'Original three-form fit','Original three + speed term','Original midpoint','Linear approximation'};
colors=[.05 .3 .85;.85 .15 .1;.4 .4 .4;.15 .6 .25];rows=struct([]);evaluations=cell(size(cases));
for k=1:N
    item=cases{k};q=item.runs.forward;
    [old,oldR]=rearranged_invariant_forms(q.X,item.design,q.state_derivative);
    old0=rearranged_invariant_forms(item.initial_state',item.design);
    [C,Cdot,info]=velocity_correction_term(q.X,item.design,q.state_derivative);
    C0=velocity_correction_term(item.initial_state',item.design);
    drift=[(old-old0)*old_fit.weights, ...
        (old-old0)*new_fit.weights+new_fit.velocity_gain*(C-C0),(old-old0)*[.5;0;.5]];
    residual=[oldR*old_fit.weights,oldR*new_fit.weights+new_fit.velocity_gain*Cdot,oldR*[.5;0;.5]];
    % Same nominal speed and first-order scale as the nonlinear candidates.
    % I_L=sigma3+kappa*theta; kappa=JW1*V0/c is held constant.
    linear=q.X(:,3)+item.design.kappa*q.X(:,7);
    linear0=item.initial_state(3)+item.design.kappa*item.initial_state(7);
    drift=[drift linear-linear0];
    residual=[residual q.state_derivative(:,3)+item.design.kappa*q.state_derivative(:,7)];
    evaluations{k}=struct('time',q.t,'drift',drift,'residual',residual,'speed',info);
    idx=q.t<=options.plot_duration;t=q.t(idx);span=t(end)-t(1);
    for j=1:numel(names)
        row=struct('theta0_deg',item.spec(1),'method',string(names{j}),'duration_s',span, ...
            'max_drift',max(abs(drift(idx,j))),'rms_drift',sqrt(trapz(t,drift(idx,j).^2)/span), ...
            'rms_residual',sqrt(trapz(t,residual(idx,j).^2)/span));
        if isempty(rows),rows=row;else,rows(end+1)=row;end %#ok<AGROW>
    end
    for row=1:3
        ax=nexttile(tl,k+(row-1)*N);hold(ax,'on');grid(ax,'on');
        if row<=2
            y=drift;if row==2,y=residual;end
            for j=1:numel(names)
                style='-';if j==3,style='--';elseif j==4,style=':';end
                plot(ax,t,y(idx,j),style,'Color',colors(j,:),'LineWidth',1.5,'DisplayName',names{j});
            end
            if row==1,ylabel(ax,'Level drift (rad/s)');else,ylabel(ax,'Actual residual (rad/s^2)');end
        else
            plot(ax,t,info.V(idx),'b-','LineWidth',1.4,'DisplayName','Actual phi dot');
            yline(ax,item.design.V,'k--','DisplayName','Nominal V0');ylabel(ax,'V = phi dot (rad/s)');
        end
        title(ax,sprintf('IC theta = %.4g deg',item.spec(1)));xlabel(ax,'Time (s)');legend(ax,'Location','best','FontSize',8);
    end
end
tuned_invariant_comparison=struct('options',options,'original_fit',old_fit,'four_term_fit',new_fit, ...
    'metrics',struct2table(rows),'evaluations',{evaluations},'figure',fig);
fprintf('Original weights [sigma theta rod]: [%.9g %.9g %.9g]\n',old_fit.weights);
fprintf('Four-term fit: original weights [%.9g %.9g %.9g], speed coefficient %.9g\n',new_fit.weights,new_fit.velocity_gain);
fprintf('Joint training RMS: three %.9g -> four %.9g (nested least squares).\n',old_fit.joint_rms_drift,new_fit.joint_rms_drift);
disp(tuned_invariant_comparison.metrics);
fprintf('Both ICs enter each fit; these are training comparisons, not independent validation.\n');

