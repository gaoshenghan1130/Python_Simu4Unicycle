% Variable-speed correction: sigma3 form, theta form, rod form, fixed combination.
% Full plant/controller unchanged. Display only; optional weight tuning, no automatic saving.
%% Adjustable parameters
options.theta_values=[4.1 4.2];
options.forward_duration=20;options.backward_duration=20;
options.run_backward=true;options.speed=1.2;
% Reuse the latest constant-speed three-term weights (integral theta form), no refitting.
options.weights=[.746066041172;-.177218777588;.431152736416]; % sigma, theta, rod
options.tune_weights=false;options.tune_duration=4;
options.plot_duration=4;options.show_figures=true;
options.plot_comparison=true;options.plot_state_space=true;options.plot_state_history=true;
options.Q_error=[2 2 20 20];options.rho_force=.1;
options.lean_limit_deg=89;options.body_limit_deg=89;
options.rod_stop=Inf;options.force_limit=Inf;
options.rel_tol=1e-8;options.abs_tol=1e-10;options.max_step=.01;
options.mass_rcond_min=1e-10;
if exist('variable_speed_options','var')
    fields=fieldnames(variable_speed_options);
    for k=1:numel(fields)
        assert(isfield(options,fields{k}),'Unknown option: %s',fields{k});
        options.(fields{k})=variable_speed_options.(fields{k});
    end
end
full_root=fileparts(fileparts(mfilename('fullpath')));
addpath(full_root,fullfile(full_root,'config'),fullfile(full_root,'analysis','invariant_surface'));
names={'Speed-corrected sigma3 form','Speed-corrected theta form', ...
    'Speed-corrected rod form','Fixed three-form combination'};
seed_cache=containers.Map;case_cache=containers.Map;
cases=cell(size(options.theta_values));evaluations=cell(size(cases));rows=struct([]);
for k=1:numel(cases)
    spec=[options.theta_values(k) 0 0 options.speed 1 1];
    item=make_case(spec,options,seed_cache,case_cache);
    if options.run_backward
        item.runs.backward=simulate_invariant_trajectory(item.initial_state,item.design,item.config,options.backward_duration,-1);
    end
    cases{k}=item;
end
original_weights=options.weights;fit=[];
if options.tune_weights
    fit=fit_variable_speed_invariant_weights(cases,options.tune_duration);
    options.weights=fit.weights;
    names{4}='Tuned three-form combination';
    names{5}='Previous fixed combination';
end
for k=1:numel(cases)
    item=cases{k};q=item.runs.forward;
    [v,R,info]=variable_speed_invariant_forms(q.X,item.design,options.weights,q.state_derivative);
    initial=variable_speed_invariant_forms(item.initial_state',item.design,options.weights);
    if options.tune_weights
        [old,old_R]=variable_speed_invariant_forms(q.X,item.design,original_weights,q.state_derivative);
        old_initial=variable_speed_invariant_forms(item.initial_state',item.design,original_weights);
        v=[v old(:,4)];R=[R old_R(:,4)];initial=[initial old_initial(4)];
    end
    drift=v-initial;evaluations{k}=struct('time',q.t,'value',v,'drift',drift,'residual',R,'speed',info);
    idx=q.t<=options.plot_duration;t=q.t(idx);span=t(end)-t(1);
    for j=1:numel(names)
        row=struct('theta0_deg',item.spec(1),'method',string(names{j}),'duration_s',span, ...
            'max_drift',max(abs(drift(idx,j))),'rms_drift',sqrt(trapz(t,drift(idx,j).^2)/span), ...
            'rms_residual',sqrt(trapz(t,R(idx,j).^2)/span));
        if isempty(rows),rows=row;else,rows(end+1)=row;end %#ok<AGROW>
    end
end
figures=gobjects(0);
if options.plot_comparison,figures(end+1)=plot_comparison(cases,evaluations,names,options);end
for k=1:numel(cases)
    item=cases{k};
    if options.plot_state_space,figures(end+1)=plot_space(item,names,options);end
    if options.plot_state_history
        modes=fieldnames(item.runs)';
        item.plot_comparison=struct('modes',{modes},'labels',{modes}, ...
            'colors',[.05 .3 .85;.85 .15 .1],'styles',{{'-','--'}}, ...
            'heading',sprintf('IC %.4g deg | variable-speed invariant diagnostics | unchanged full plant',options.theta_values(k)));
        figures(end+1)=plot_reduced_comparison_states(item,options.show_figures);
    end
end
variable_speed_report=struct('options',options,'cases',{cases},'evaluations',{evaluations}, ...
    'method_names',{names},'metrics',struct2table(rows),'figures',figures, ...
    'fit',fit,'original_weights',original_weights);
disp(variable_speed_report.metrics);
fprintf('Weights [sigma theta rod] = [%.9g %.9g %.9g]; tuning enabled: %d.\n',options.weights,options.tune_weights);
if options.tune_weights
    fprintf('Fitted jointly to the displayed ICs, first %.4g s; these are training results. Condition number %.6g.\n',options.tune_duration,fit.condition_number);
end
fprintf('Yellow 3D surfaces are V=V0 slices of FOUR-variable candidates, not unique projected invariant surfaces.\n');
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

function fig=plot_comparison(cases,data,names,o)
fig=newfigure(o,'Variable-speed invariant comparison');fig.Position(4)=1150;
N=numel(cases);tl=tiledlayout(fig,4,N,'TileSpacing','compact','Padding','compact');
if o.tune_weights,heading='Variable-speed correction | tuned versus previous weights';
else,heading='Variable-speed correction | four candidates | fixed weights, no tuning';end
title(tl,heading);colors=feval('lines',numel(names));
for k=1:N
    q=data{k};ix=q.time<=o.plot_duration;
    for row=1:4
        ax=nexttile(tl,k+(row-1)*N);hold(ax,'on');grid(ax,'on');
        if row<=2
            y=q.drift;if row==2,y=q.residual;end
            for j=1:numel(names)
                style='-';if j==5,style='--';end
                plot(ax,q.time(ix),y(ix,j),style,'Color',colors(j,:),'LineWidth',1.4,'DisplayName',names{j});
            end
            if row==1,ylabel(ax,'Level drift (rad/s)');else,ylabel(ax,'Actual residual (rad/s^2)');end
        elseif row==3
            plot(ax,q.time(ix),q.speed.V(ix),'b-','LineWidth',1.4,'DisplayName','Actual phi dot');
            yline(ax,cases{k}.design.V,'k--','DisplayName','Nominal V0');ylabel(ax,'V = phi dot (rad/s)');
        else
            plot(ax,q.time(ix),q.speed.Vdot(ix),'b-','LineWidth',1.4,'DisplayName','Actual phi ddot');
            ylabel(ax,'V dot = phi ddot (rad/s^2)');
        end
        xlabel(ax,'Time (s)');title(ax,cases{k}.label);legend(ax,'Location','best','FontSize',7);
    end
end
end

function fig=plot_space(item,names,o)
fig=newfigure(o,sprintf('IC %.4g deg: four variable-speed candidates',item.spec(1)));
tl=tiledlayout(fig,2,2,'TileSpacing','compact','Padding','compact');
d=item.design;p=d.p;modes=fieldnames(item.runs);allX=[];
for k=1:numel(modes),allX=[allX;item.runs.(modes{k}).X];end %#ok<AGROW>
thlim=max(-89.5,min(89.5,padded(rad2deg(allX(:,7)),1)));
slim=padded(allX(:,3),.05);rlim=padded(allX(:,9),.02);
initial=variable_speed_invariant_forms(item.initial_state',d,o.weights);
[th,ss]=meshgrid(deg2rad(linspace(thlim(1),thlim(2),101)),linspace(slim(1),slim(2),101));
om=ss./cos(th);a=p.mr*om.^2.*sin(th).*cos(th);
b=p.g*p.mr*cos(th)-d.V*p.R*p.mr*om.*sin(th)+p.R*p.mr*om.^2.*cos(2*th);
z=-d.GT*sin(th)-d.V*d.H*om.*cos(th)+d.KT*om.^2.*sin(th).*cos(th);
disc=b.^2-4*a.*z;re=nan(size(th));good=disc>=0;
re(good)=-2*z(good)./(b(good)+sqrt(disc(good)));
[tt,rr]=meshgrid(deg2rad(linspace(thlim(1),thlim(2),141)),linspace(rlim(1),rlim(2),141));
X=zeros(numel(tt),12);X(:,7)=tt(:);X(:,9)=rr(:);X(:,2)=d.V;
v0=variable_speed_invariant_forms(X,d,o.weights);
% Hold PHYSICAL phi_dot=V0 for the nominal-speed slice, not sigma2=V0.
X(:,3)=1;X(:,2)=d.V+tan(X(:,7));v1=variable_speed_invariant_forms(X,d,o.weights);
colors=[.05 .3 .85;.85 .15 .1];
for j=1:4
    ax=nexttile(tl);hold(ax,'on');grid(ax,'on');
    surf(ax,rad2deg(th),ss,re,'FaceColor',[.25 .65 .9],'FaceAlpha',.18,'EdgeColor','none','DisplayName','Equilibrium sheet at V0');
    coefficient=v1(:,j)-v0(:,j);sy=(initial(j)-v0(:,j))./coefficient;
    sy(abs(coefficient)<1e-7|sy<slim(1)|sy>slim(2))=NaN;
    surf(ax,rad2deg(tt),reshape(sy,size(tt)),rr,'FaceColor',[1 .85 .1],'FaceAlpha',.3, ...
        'EdgeColor','none','DisplayName','Candidate level set: V=V0 slice');
    for k=1:numel(modes)
        q=item.runs.(modes{k});plot3(ax,rad2deg(q.X(:,7)),q.X(:,3),q.X(:,9), ...
            'Color',colors(k,:),'LineWidth',1.8,'DisplayName',modes{k});
    end
    x0=item.initial_state;plot3(ax,rad2deg(x0(7)),x0(3),x0(9),'ko','MarkerFaceColor','k','DisplayName','IC');
    xlabel(ax,'theta (deg)');ylabel(ax,'sigma3 (rad/s)');zlabel(ax,'r (m)');
    title(ax,names{j});xlim(ax,thlim);ylim(ax,slim);zlim(ax,rlim);view(ax,[-40 22]);
    if j==1,legend(ax,'Location','best','FontSize',7);end
end
title(tl,sprintf('IC %.4g deg | yellow: V=V0 slice | actual V varies along trajectory',item.spec(1)));
end

function lim=padded(x,pad)
lo=min(x);hi=max(x);extra=max(pad,.1*(hi-lo));lim=[lo-extra hi+extra];
end
function fig=newfigure(o,name)
vis='off';if o.show_figures,vis='on';end
fig=figure('Visible',vis,'Color','w','Position',[40 40 1500 900],'Name',name);
end
