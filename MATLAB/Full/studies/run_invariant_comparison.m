% Single entry: candidate comparison, residual decomposition and validation.
% All candidates use the same trajectories; this does not change control laws.
% Display only: no automatic PNG, FIG or data export.

%% Weight and plot switches (edit these first)
options.tune_weights=false; % false: fixed constants below; true: refit this run only
options.weights=[.746066041172;-.177218777588;.431152736416]; % [sigma; theta; rod], sum=1
% To keep a newly tuned result, copy report.fit.common_weights into options.weights.
options.show_figures=true;
options.plot_comparison=true;    % Invariant drift, residual and forward velocity
options.plot_state_space=false;   % 3D state-space trajectories and yellow surface
options.plot_state_history=false; % State curves versus time
options.plot_backward=false;     % Separate backward drift/residual comparison
options.plot_decomposition=false;% Midpoint residual decomposition
options.plot_validation=true;    % Only when run_validation=true

%% Simulation and fitting parameters
options.theta_values=[4.1 4.2];
options.forward_duration=20;options.backward_duration=20;
options.speed=1.2;
options.run_backward=true;options.run_validation=false;
options.fit_duration=4; % weight-fitting and comparison window
options.training_theta_deg=4.1; % Single-IC fit, only when tune_weights=true
options.common_training_theta_deg=[4.1 4.2]; % Joint fit, only when tune_weights=true
options.Q_error=[2 2 20 20];options.rho_force=.1;
options.lean_limit_deg=89;options.body_limit_deg=89;
options.rod_stop=Inf;options.force_limit=Inf;
options.rel_tol=1e-8;options.abs_tol=1e-10;options.max_step=.01;
options.mass_rcond_min=1e-10;
options.plot_duration=4;       % Inf shows the whole forward trajectory
options.plot_methods={'Linear','Baseline nonlinear','Theta form','Rod','Midpoint','Common three-form combination'};
% 'Linear' plots I_L=sigma3+kappa*theta and its actual full-model derivative.
options.surface_method='Common three-form combination'; % Yellow surface: selected fixed/tuned combination
% 'Baseline nonlinear' = original I_sigma surface:
%   sigma3*((c+mr*r^2)*cos(theta)-R*mr*r*sin(theta))/c + kappa*sin(theta) = C0
% 'Linear' = original yellow plane: sigma3 + kappa*theta = C0
% 'Theta form' = latest integrating factor: mu*sigma3 + integral(mu*q)
% 'Rod' = individual rod rearrangement
% 'Midpoint' = 0.5*I_sigma + 0.5*I_r (no fitting)
% 'Common three-form combination' = options.weights unless tune_weights=true
% Here C0 denotes each candidate's own initial value, not always the linear C0.
% Optional programmatic overrides; otherwise edit the settings above.
if exist('invariant_options','var')
    fields=fieldnames(invariant_options);
    for k=1:numel(fields)
        assert(isfield(options,fields{k}),'Unknown invariant_options field: %s',fields{k});
        options.(fields{k})=invariant_options.(fields{k});
    end
end

%% Simulate once per condition; reuse the same runs in every comparison
full_root=fileparts(fileparts(mfilename('fullpath')));
addpath(full_root,fullfile(full_root,'config'),fullfile(full_root,'analysis','invariant_surface'));
seed_cache=containers.Map;case_cache=containers.Map;
fit=[];
cases=cell(size(options.theta_values));
for k=1:numel(cases)
    spec=[options.theta_values(k) 0 0 options.speed 1 1];
    fprintf('Comparison IC %.4g deg ...\n',spec(1));
    cases{k}=make_case(spec,options,seed_cache,case_cache);
    if options.run_backward
        cases{k}.runs.backward=simulate_invariant_trajectory(cases{k}.initial_state, ...
            cases{k}.design,cases{k}.config,options.backward_duration,-1);
    end
end
if options.tune_weights
    training=make_case([options.training_theta_deg 0 0 options.speed 1 1],options,seed_cache,case_cache);
    fit=fit_three_forms(training,options);
    common_cases=cell(size(options.common_training_theta_deg));
    for k=1:numel(common_cases)
        common_cases{k}=make_case([options.common_training_theta_deg(k) 0 0 options.speed 1 1], ...
            options,seed_cache,case_cache);
    end
    fit.common_weights=fit_common_forms(common_cases,options);
    fit.common_training_theta_deg=options.common_training_theta_deg;
    fit.tuned=true;
else
    w=options.weights(:);
    assert(numel(w)==3&&all(isfinite(w))&&abs(sum(w)-1)<1e-9, ...
        'options.weights must contain three finite constants summing to one.');
    fit=struct('weights',w,'common_weights',w,'tuned',false, ...
        'training_theta_deg',[],'common_training_theta_deg',[], ...
        'duration',0,'objective','fixed weights; no fitting', ...
        'condition_number',NaN);
    fprintf('Fixed weights [sigma theta rod] = [%.9g %.9g %.9g]; tuning OFF.\n',w);
end
[metrics,evaluations,method_names]=measure_cases(cases,fit,options);
figures=gobjects(0);
if options.plot_comparison
    figures(end+1)=plot_comparison(cases,evaluations,method_names,options,'forward');
end
if options.plot_backward&&options.run_backward
    figures(end+1)=plot_comparison(cases,evaluations,method_names,options,'backward');
end
if options.plot_decomposition
    figures(end+1)=plot_decomposition(cases,evaluations,options);
end
for k=1:numel(cases)
    if options.plot_state_space,figures(end+1)=plot_space(cases{k},fit,options);end
    if options.plot_state_history
        item=cases{k};modes=fieldnames(item.runs)';
        item.plot_comparison=struct('modes',{modes},'labels',{modes}, ...
            'colors',[.05 .3 .85;.85 .15 .1],'styles',{{'-','--'}}, ...
            'heading',sprintf('IC %.4g deg | original full-model trajectories',options.theta_values(k)));
        figures(end+1)=plot_reduced_comparison_states(item,options.show_figures);
    end
end
validation_metrics=table;validation_cases={};
if options.run_validation
    specs=validation_specs(options);
    validation_cases=cell(size(specs,1),1);
    for k=1:size(specs,1)
        fprintf('Validation %d/%d: %s ...\n',k,size(specs,1),specs{k,1});
        validation_cases{k}=make_case(cell2mat(specs(k,2:end)),options,seed_cache,case_cache);
        validation_cases{k}.label=string(specs{k,1});
    end
    [validation_metrics,~,~]=measure_cases(validation_cases,fit,options);
    validation_metrics=validation_metrics(ismember(validation_metrics.method,["Baseline nonlinear","Midpoint"]),:);
    if options.plot_validation
        figures(end+1)=plot_validation(validation_metrics,validation_cases,options);
    end
end
report=struct('options',options,'fit',fit,'cases',{cases},'evaluations',{evaluations}, ...
    'method_names',{method_names},'metrics',metrics,'validation_cases',{validation_cases}, ...
    'validation_metrics',validation_metrics,'figures',figures);
selected=metrics.direction=="forward"&metrics.window=="first4s";
disp(metrics(selected,{'label','method','duration_s','max_drift','rms_drift','rms_residual'}));
if ~isempty(validation_metrics)
    v=validation_ratios(validation_metrics,validation_cases);
    fprintf('Fixed midpoint, first-window improvement: drift RMS %d/%d, peak %d/%d, actual residual RMS %d/%d.\n', ...
        sum(v.rms_ratio<1),height(v),sum(v.peak_ratio<1),height(v),sum(v.residual_ratio<1),height(v));
    report.validation_ratios=v;disp(v);
end

function item=make_case(spec,o,seeds,cache)
key=sprintf('%.16g,',spec);
if isKey(cache,key),item=cache(key);return;end
speedkey=sprintf('%.16g',spec(4));
if ~isKey(seeds,speedkey)
    cfg=struct('theta0_deg',0,'duration',.001,'speed',spec(4),'rod_stop',o.rod_stop, ...
        'force_limit',o.force_limit,'lean_limit_deg',o.lean_limit_deg,'body_limit_deg',o.body_limit_deg, ...
        'plant','full','equilibrium_model','nonlinear','rod_reference','state', ...
        'track_rod_reference_rate',false,'theta_cubic_gain',0,'balance_gain',[], ...
        'show_figures',false,'save_figures',false,'save_data',false);
    evalc('seed=run_study(''feedforward_comparison'',cfg);');
    seeds(speedkey)=seed;
else,seed=seeds(speedkey);end
item=seed;d=seed.design;cfg=seed.config;
cfg.duration=o.forward_duration;cfg.rel_tol=o.rel_tol;cfg.abs_tol=o.abs_tol;
cfg.max_step=o.max_step;cfg.mass_rcond_min=o.mass_rcond_min;
feedback=balance_current_rod_design(d,o.Q_error,o.rho_force,false);
d.ell=spec(5)*feedback.gain;d.Kl=spec(6)*d.Kl;
x0=zeros(12,1);x0(2)=d.V;x0(7)=deg2rad(spec(1));x0(1)=spec(2);
x0(4)=spec(3)-d.p.R*x0(1); % physical rod_dot, not sigma_r
assert(abs(x0(4)+d.p.R*x0(1)-spec(3))<1e-14);
d.C0=x0(3)+d.kappa*x0(7);d.omega_e=d.C0;d.Omega_e=d.C0;
[d.r_e,d.F_e]=eigenline_reference(0,d.Omega_e,d);
d.ye=[0;0;d.r_e;0;d.omega_e];d=balance_feedforward_diagnostics(d,cfg);
item.design=d;item.config=cfg;item.initial_state=x0;item.spec=spec;
item.label=string(sprintf('theta %.4g',spec(1)));
item.runs=struct('forward',simulate_invariant_trajectory(x0,d,cfg,o.forward_duration,1));
cache(key)=item;
end

function fit=fit_three_forms(item,o)
q=item.runs.forward;idx=q.t<=o.fit_duration;t=q.t(idx);
v=rearranged_invariant_forms(q.X(idx,:),item.design);
v0=rearranged_invariant_forms(item.initial_state',item.design);
e=v-v0;
% w_sigma=1-w_theta-w_r. Exact time-weighted least squares, no grid.
A=[e(:,2)-e(:,1),e(:,3)-e(:,1)];y=-e(:,1);
dt=diff(t);weights=[dt(1);dt(1:end-1)+dt(2:end);dt(end)]/2;
Aw=A.*sqrt(weights);yw=y.*sqrt(weights);
u=Aw\yw;w=[1-sum(u);u];
fit=struct('weights',w,'training_theta_deg',item.spec(1),'duration',t(end), ...
    'objective','time-weighted RMS level drift','condition_number',cond(Aw));
fprintf('Three-form weights [sigma theta rod] = [%.9g %.9g %.9g]; sum %.12g; training IC %.4g deg ONLY.\n',w,sum(w),item.spec(1));
end

function w=fit_common_forms(cases,o)
AA=[];yy=[];
for k=1:numel(cases)
    item=cases{k};q=item.runs.forward;idx=q.t<=o.fit_duration;t=q.t(idx);
    v=rearranged_invariant_forms(q.X(idx,:),item.design);
    v0=rearranged_invariant_forms(item.initial_state',item.design);e=v-v0;
    dt=diff(t);wt=[dt(1);dt(1:end-1)+dt(2:end);dt(end)]/2/(t(end)-t(1));
    AA=[AA;[e(:,2)-e(:,1),e(:,3)-e(:,1)].*sqrt(wt)]; %#ok<AGROW>
    yy=[yy;-e(:,1).*sqrt(wt)]; %#ok<AGROW>
end
u=AA\yy;w=[1-sum(u);u];
fprintf('Common weights [sigma theta rod] = [%.9g %.9g %.9g]; joint training ICs: %s deg.\n', ...
    w,mat2str(o.common_training_theta_deg));
end

function [v,names,R]=evaluate(X,d,fit,dx)
if nargin<4,dx=[];end
p=d.p;c=p.JPz+p.JR+p.JW2;
t=X(:,7);s=X(:,3);r=X(:,9);
linear=s+d.kappa*t;
baseline=(s.*((c+p.mr*r.^2).*cos(t)-p.R*p.mr*r.*sin(t)) ...
    +p.JW1*d.V*sin(t))/c;
correction=p.R*p.mr*r.*s.*sin(t)/c;
v=[linear baseline baseline+correction baseline+.5*correction];
[three,three_R]=rearranged_invariant_forms(X,d,dx);
v=[v three(:,2) three*fit.weights three*fit.common_weights];
names={'Linear','Baseline nonlinear','Rod','Midpoint','Theta form','Three-form combination','Common three-form combination'};
R=[];
if ~isempty(dx)
    % Full-state chain rule, with no fixed-speed approximation in the derivative.
    bt=(p.JW1*d.V*cos(t)-s.*((c+p.mr*r.^2).*sin(t)+p.R*p.mr*r.*cos(t)))/c;
    br=s.*(2*p.mr*r.*cos(t)-p.R*p.mr*sin(t))/c;
    bs=((c+p.mr*r.^2).*cos(t)-p.R*p.mr*r.*sin(t))/c;
    bd=bt.*dx(:,7)+br.*dx(:,9)+bs.*dx(:,3);
    cd=p.R*p.mr/c*(r.*s.*cos(t).*dx(:,7)+s.*sin(t).*dx(:,9)+r.*sin(t).*dx(:,3));
    R=[dx(:,3)+d.kappa*dx(:,7) bd bd+cd bd+.5*cd three_R(:,2) three_R*fit.weights three_R*fit.common_weights];
end
end

function [T1,T2,delta]=decompose(q,d)
p=d.p;c=p.JPz+p.JR+p.JW2;dc=-p.JW1-(p.JPy+p.JPz-p.JPx);
th=q.X(:,7);s=q.X(:,3);r=q.X(:,9);dx=q.state_derivative;
T1=s.*(p.R*p.mr*r.*(1./cos(th)+.5*cos(th))+dc*sin(th)).*dx(:,7)/c;
T2=.5*p.R*p.mr*sin(th).*(r.*dx(:,3)-s.*dx(:,9))/c;
delta=q.candidate.reduction_mismatch;
end

function [metrics,data,names]=measure_cases(cases,fit,o)
rows=struct([]);data=cell(numel(cases),2);
for n=1:numel(cases)
    item=cases{n};modes=fieldnames(item.runs);
    for j=1:numel(modes)
        q=item.runs.(modes{j});t=q.t;
        [v,names,R]=evaluate(q.X,item.design,fit,q.state_derivative);
        initial=evaluate(item.initial_state',item.design,fit);e=v-initial;
        [T1,T2,delta]=decompose(q,item.design);
        assert(max(abs(R(:,4)-T1-T2-delta))<1e-8*max(1,max(abs(R(:,4)))),'Midpoint decomposition mismatch.');
        data{n,j}=struct('time',t,'drift',e,'residual',R,'terms',[T1 T2 delta]);
        windows={'all'};
        if strcmp(modes{j},'forward'),windows=[windows {'first4s','before_first_exit_20deg'}];end
        for w=1:numel(windows)
            idx=true(size(t));
            if strcmp(windows{w},'first4s'),idx=abs(t-t(1))<=o.fit_duration;end
            if strcmp(windows{w},'before_first_exit_20deg')
                first=find(abs(q.X(:,7))>deg2rad(20),1);
                if ~isempty(first),idx(first:end)=false;end
            end
            if nnz(idx)<2,continue;end
            tt=t(idx);duration=abs(tt(end)-tt(1));
            rms=@(x)sqrt(abs(trapz(tt,x(idx).^2))/duration);
            l1=@(x)abs(trapz(tt,abs(x(idx))));
            cancel=1-l1(R(:,4))/max(eps,l1(T1)+l1(T2)+l1(delta));
            for k=1:numel(names)
                row=struct('label',item.label,'direction',string(modes{j}),'window',string(windows{w}), ...
                    'duration_s',duration,'end_time_s',t(end),'completed',q.completed, ...
                    'stop_reason',string(q.stop_reason),'method',string(names{k}), ...
                    'max_drift',max(abs(e(idx,k))),'rms_drift',rms(e(:,k)), ...
                    'max_residual',max(abs(R(idx,k))),'rms_residual',rms(R(:,k)), ...
                    'theta_term_rms',rms(T1),'antisymmetric_term_rms',rms(T2), ...
                    'full_mismatch_rms',rms(delta),'cancellation_fraction',cancel);
                if isempty(rows),rows=row;else,rows(end+1)=row;end %#ok<AGROW>
            end
        end
    end
end
metrics=struct2table(rows);
end

function fig=plot_comparison(cases,data,names,o,direction)
j=1;if strcmp(direction,'backward'),j=2;end
fig=newfigure(o,sprintf('Invariant comparison: %s',direction));
tl=tiledlayout(fig,3,numel(cases),'TileSpacing','compact','Padding','compact');
fig.Position(4)=1100;
title(tl,sprintf('%s | nominal V held fixed in candidates | actual speed below',direction));
[found,selection]=ismember(o.plot_methods,names);assert(all(found),'Unknown plot_methods entry.');
colors=feval('lines',numel(selection));
for n=1:numel(cases)
    q=data{n,j};idx=true(size(q.time));if j==1,idx=q.time<=o.plot_duration;end
    for row=1:2
        ax=nexttile(tl,n+(row-1)*numel(cases));hold(ax,'on');grid(ax,'on');
        y=q.drift;if row==2,y=q.residual;end
        for k=1:numel(selection)
            style='-';if contains(names{selection(k)},'mix'),style='--';end
            plot(ax,q.time(idx),y(idx,selection(k)),style,'Color',colors(k,:),'LineWidth',1.5,'DisplayName',names{selection(k)});
        end
        yline(ax,0,'k:','HandleVisibility','off');xlabel(ax,'Physical time t (s)');
        if row==1,ylabel(ax,'Level drift (rad/s)');else,ylabel(ax,'Actual residual (rad/s^2)');end
        title(ax,cases{n}.label);legend(ax,'Location','best','FontSize',8);
    end
    item=cases{n};run=item.runs.(direction);
    Vactual=run.X(:,2)-run.X(:,3).*tan(run.X(:,7));
    ax=nexttile(tl,n+2*numel(cases));hold(ax,'on');grid(ax,'on');
    yyaxis(ax,'left');
    plot(ax,run.t(idx),Vactual(idx),'b-','LineWidth',1.5,'DisplayName','Actual phi dot');
    yline(ax,item.design.V,'k--','DisplayName','Nominal V');
    ylabel(ax,'V_{actual} = phi dot (rad/s)');yl=ylim(ax);
    yyaxis(ax,'right');ylim(ax,yl*item.design.p.R);ylabel(ax,'v = R V_{actual} (m/s)');
    xlabel(ax,'Physical time t (s)');title(ax,item.label);legend(ax,'Location','best','FontSize',8);
    fprintf('%s %s: actual V in shown window [%.8g, %.8g] rad/s; max deviation %.6g rad/s.\n', ...
        item.label,direction,min(Vactual(idx)),max(Vactual(idx)),max(abs(Vactual(idx)-item.design.V)));
end
end

function fig=plot_decomposition(cases,data,o)
fig=newfigure(o,'Midpoint residual decomposition');
tl=tiledlayout(fig,2,numel(cases),'TileSpacing','compact','Padding','compact');
title(tl,'Fixed midpoint: actual residual = T_theta + T_antisymmetric + full-model mismatch');
for n=1:numel(cases)
    q=data{n,1};idx=q.time<=o.plot_duration;
    ax=nexttile(tl,n);hold(ax,'on');grid(ax,'on');
    names={'T_theta','T_antisymmetric','Full-model mismatch'};
    for k=1:3,plot(ax,q.time(idx),q.terms(idx,k),'LineWidth',1.4,'DisplayName',names{k});end
    plot(ax,q.time(idx),q.residual(idx,4),'k','LineWidth',1.5,'DisplayName','Actual sum');
    xlabel(ax,'Time (s)');ylabel(ax,'rad/s^2');title(ax,cases{n}.label);legend(ax,'Location','best');
    ax=nexttile(tl,n+numel(cases));hold(ax,'on');grid(ax,'on');
    plot(ax,q.time(idx),sum(q.terms(idx,1:2),2),'DisplayName','Two reduced terms');
    plot(ax,q.time(idx),q.residual(idx,4),'k','DisplayName','Actual full-model residual');
    xlabel(ax,'Time (s)');ylabel(ax,'rad/s^2');legend(ax,'Location','best');
end
end

function specs=validation_specs(o)
s=o.speed;
specs={'theta 1.5',1.5,0,0,s,1,1;'theta -4.1',-4.1,0,0,s,1,1; ...
 'baseline 4.1',4.1,0,0,s,1,1;'theta 4.2',4.2,0,0,s,1,1; ...
 'lean rate -0.05',4.1,-.05,0,s,1,1;'lean rate +0.05',4.1,.05,0,s,1,1; ...
 'rod rate -0.02',4.1,0,-.02,s,1,1;'rod rate +0.02',4.1,0,.02,s,1,1; ...
 'speed -0.2',4.1,0,0,s-.2,1,1;'speed +0.2',4.1,0,0,s+.2,1,1; ...
 'F gain x0.8',4.1,0,0,s,.8,1;'F gain x1.2',4.1,0,0,s,1.2,1; ...
 'M gain x0.8',4.1,0,0,s,1,.8;'M gain x1.2',4.1,0,0,s,1,1.2};
assert(s>.2,'Validation speed must remain positive.');
end

function v=validation_ratios(metrics,cases)
rows=struct([]);
for k=1:numel(cases)
    select=metrics.label==cases{k}.label&metrics.direction=="forward"&metrics.window=="first4s";
    a=metrics(select&metrics.method=="Baseline nonlinear",:);b=metrics(select&metrics.method=="Midpoint",:);
    row=struct('label',cases{k}.label,'compared_duration_s',a.duration_s,'end_time_s',a.end_time_s, ...
        'rms_ratio',b.rms_drift/max(eps,a.rms_drift),'peak_ratio',b.max_drift/max(eps,a.max_drift), ...
        'residual_ratio',b.rms_residual/max(eps,a.rms_residual),'cancellation_fraction',b.cancellation_fraction);
    if isempty(rows),rows=row;else,rows(end+1)=row;end %#ok<AGROW>
end
v=struct2table(rows);
end

function fig=plot_validation(metrics,cases,o)
v=validation_ratios(metrics,cases);fig=newfigure(o,'Fixed midpoint: validation');
tl=tiledlayout(fig,2,2,'TileSpacing','compact','Padding','compact');
title(tl,'Fixed lambda = 1/2 | no fitting | first-window ratios relative to Baseline nonlinear');
values={v.rms_ratio,v.peak_ratio,v.residual_ratio,v.cancellation_fraction};
names={'Drift RMS ratio','Peak drift ratio','Actual residual RMS ratio','Three-term cancellation fraction'};
for k=1:4
    ax=nexttile(tl);bar(ax,values{k});grid(ax,'on');ylabel(ax,names{k});
    xticks(ax,1:height(v));xticklabels(ax,cellstr(v.label));xtickangle(ax,35);
    if k<4,yline(ax,1,'r--');else,ylim(ax,[0 1]);end
end
end

function fig=plot_space(item,fit,o)
fig=newfigure(o,'Forward/backward state space');tl=tiledlayout(fig,1,2,'TileSpacing','compact','Padding','compact');
[initial,names]=evaluate(item.initial_state',item.design,fit);
[ok,method]=ismember(o.surface_method,names);assert(ok,'Unknown surface_method.');
d=item.design;p=d.p;modes=fieldnames(item.runs);allX=[];
for k=1:numel(modes),allX=[allX;item.runs.(modes{k}).X];end %#ok<AGROW>
for panel=1:2
    ax=nexttile(tl);hold(ax,'on');grid(ax,'on');
    if panel==1,thlim=[-45 45];slim=[-3 3];rlim=[-1 1];
    else,thlim=max(-89.5,min(89.5,padded(rad2deg(allX(:,7)),1)));
        slim=padded(allX(:,3),.05);rlim=padded(allX(:,9),.02);end
    [th,s]=meshgrid(deg2rad(linspace(thlim(1),thlim(2),121)),linspace(slim(1),slim(2),121));
    om=s./cos(th);a=p.mr*om.^2.*sin(th).*cos(th);
    b=p.g*p.mr*cos(th)-d.V*p.R*p.mr*om.*sin(th)+p.R*p.mr*om.^2.*cos(2*th);
    z=-d.GT*sin(th)-d.V*d.H*om.*cos(th)+d.KT*om.^2.*sin(th).*cos(th);
    disc=b.^2-4*a.*z;r=nan(size(th));good=disc>=0;r(good)=-2*z(good)./(b(good)+sqrt(disc(good)));
    surf(ax,rad2deg(th),s,r,'FaceColor',[.25 .65 .9],'FaceAlpha',.2,'EdgeColor','none','DisplayName','Equilibrium surface');
    [th,r]=meshgrid(deg2rad(linspace(thlim(1),thlim(2),161)),linspace(rlim(1),rlim(2),161));
    X=zeros(numel(th),12);X(:,7)=th(:);X(:,9)=r(:);v0=evaluate(X,d,fit);
    X(:,3)=1;v1=evaluate(X,d,fit);coefficient=v1(:,method)-v0(:,method);
    s=(initial(method)-v0(:,method))./coefficient;
    s(abs(coefficient)<1e-7|s<slim(1)|s>slim(2))=NaN;
    surf(ax,rad2deg(th),reshape(s,size(th)),r,'FaceColor',[1 .85 .1],'FaceAlpha',.3, ...
        'EdgeColor','none','DisplayName',[o.surface_method ' level surface']);
    colors=[.05 .3 .85;.85 .15 .1];
    for k=1:numel(modes)
        q=item.runs.(modes{k});plot3(ax,rad2deg(q.X(:,7)),q.X(:,3),q.X(:,9), ...
            'Color',colors(k,:),'LineWidth',2,'DisplayName',modes{k});
    end
    x0=item.initial_state;plot3(ax,rad2deg(x0(7)),x0(3),x0(9),'ko','MarkerFaceColor','k','DisplayName','Original IC');
    xlabel(ax,'\theta (deg)');ylabel(ax,'\sigma_3 (rad/s)');zlabel(ax,'r (m)');
    xlim(ax,thlim);ylim(ax,slim);zlim(ax,rlim);view(ax,[-40 22]);
    if panel==1,title(ax,'Wide view');legend(ax,'Location','best','FontSize',8);else,title(ax,'Local view');end
end
direction_label='blue: forward';
if isfield(item.runs,'backward'),direction_label=[direction_label '; red: backward'];end
title(tl,sprintf('%s | yellow: %s | %s',item.label,o.surface_method,direction_label));
end

function lim=padded(x,pad)
lo=min(x);hi=max(x);extra=max(pad,.1*(hi-lo));lim=[lo-extra hi+extra];
end

function fig=newfigure(o,name)
vis='off';if o.show_figures,vis='on';end
fig=figure('Visible',vis,'Color','w','Position',[40 40 1500 900],'Name',name);
end
