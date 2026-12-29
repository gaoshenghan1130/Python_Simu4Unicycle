function study = run_hardware_feedforward_comparison(overrides)
%RUN_HARDWARE_FEEDFORWARD_COMPARISON Match full-model ICs to each experiment.
% Run: study = run_hardware_feedforward_comparison;
% Settings are below. No PNG/PDF is written. Run data stay in study.
% Example: study=run_hardware_feedforward_comparison(struct('showFigures',false,...
%                'saveData',true,'startOffsets',[0 .1 .2]));
%
% IMPORTANT: telemetry has no controller/CBF configuration or motor commands.
% CS=3 and fixed/current modes were confirmed by the user. Remaining settings
% below are reconstructed where telemetry does not record them.
% Motor output is current in firmware, torque in model_rhs; the conversion
% must be calibrated before interpreting the fit as a physical validation.

if nargin < 1, overrides = struct(); end
caseDir = fileparts(mfilename('fullpath'));
cfg.modelRoot = fileparts(fileparts(caseDir));
cfg.logDir = fullfile(caseDir,'data');
cfg.files = {'fixedwithoutreset.csv','currentFFwithoutreset.csv','currentFFwithreset.csv'};
cfg.labels = {'Fixed / no reset','Current FF / no reset','Current FF / theta reset'};
cfg.startOffsets = [0 .1 .2];      % exact times relative to launch, seconds
cfg.duration = 5;                 % per-run prediction horizon, seconds
cfg.totalDuration = [];           % common end time/x-axis from launch; default duration
cfg.launchIndex = 1;
% User confirmed all three runs used CS=3; fixed used both fixed references.
cfg.forceModes = {'fixed','state','state'};
cfg.rodModes = {'fixed','state','state'};
% Use the embedded gain for all three trials, not a newly designed LQR.
% If the fixed run used a different gain, replace the first row here.
cfg.gains = repmat([-45.47617281 89.08267720 510.80754111 -14.14213562],3,1);
cfg.signs = [1 1 1; -1 -1 -1; 1 1 1]; % DISPLAY ONLY: theta, r, yaw rate
cfg.rodDamping = 6.5;
cfg.dampingFF = true;
cfg.cbfEnabled = true;            % firmware driver after rod initialization
cfg.cbfLimit = .07;               % m; firmware HOCBF alpha1=20, alpha2=100
cfg.motorNmPerCommand = 1;        % ASSUMPTION, not a measured torque constant
cfg.stopAtCurrentLimit = true;    % driver stops at abs(command)>=5 A
cfg.stopLimits = [deg2rad(45) .12 deg2rad(45)]; % theta,r,gamma model validity
cfg.simulationYawPlotSign = 1;    % display only, leaves dynamics/metrics unchanged
cfg.showFigures = true;
cfg.saveData = false;
cfg.outDir = fullfile(caseDir,'results','simulation_comparison');
fields = fieldnames(overrides);
for k=1:numel(fields)
    assert(isfield(cfg,fields{k}),'Unknown option: %s',fields{k});
    cfg.(fields{k}) = overrides.(fields{k});
end
if isempty(cfg.totalDuration), cfg.totalDuration=cfg.duration; end
assert(isscalar(cfg.totalDuration) && isfinite(cfg.totalDuration) && cfg.totalDuration>0);
assert(all(cfg.startOffsets < cfg.totalDuration),'All IC offsets must be less than totalDuration.');
assert(all(isfinite(cfg.startOffsets)) && all(cfg.startOffsets>=0));
assert(isscalar(cfg.duration) && isfinite(cfg.duration) && cfg.duration>0);
assert(isscalar(cfg.simulationYawPlotSign) && abs(cfg.simulationYawPlotSign)==1);
assert(cfg.motorNmPerCommand~=0 && isfinite(cfg.motorNmPerCommand));
assert(numel(cfg.files)==numel(cfg.labels) && size(cfg.gains,1)==numel(cfg.files));
assert(isequal(size(cfg.signs),[numel(cfg.files),3]) && all(abs(cfg.signs(:))==1));
assert(all(ismember(cfg.forceModes,{'fixed','state'})) && all(ismember(cfg.rodModes,{'fixed','state'})));
assert(isfile(fullfile(cfg.modelRoot,'model','model_rhs.m')), 'Full model not found: %s',cfg.modelRoot);
addpath(fullfile(cfg.modelRoot,'model'));
reference = jsondecode(fileread(fullfile(caseDir,'data','balancing_matlab_reference.json')));
p = reference.model; p.BR=cfg.rodDamping;
d = reference; d.Kl = reference.Kl(:)';
notes = {'USER CONFIRMED: all trials CS=3; fixed uses both fixed references; current uses both current references.', ...
    'Embedded current-reference gain assumed for all trials; historical BLE values unrecorded.', ...
    'Dynamics use native logged signs; current/no-reset theta,r,yaw are inverted only for display.', ...
    'Motor Nm per command is an uncalibrated assumption; no actuator lag/friction model.', ...
    'CBF/damping settings reconstructed from present firmware, not measured in CSV.', ...
    'xG,yG unlogged and set to zero: translation symmetry does not affect shape dynamics.', ...
    'IC linearly interpolated at exact offsets; no derivative fitting or theta zeroing.', ...
    'Only experimental comparison/metrics stop before measured validity limits; simulation has its own horizon and stop events.', ...
    'Measured theta in reset trial retained; physical IMU offset is unavailable.'};
fprintf('CONFIGURATION AND ASSUMPTIONS (review before drawing physical conclusions):\n');
fprintf(' - %s\n',notes{:});
study = struct('config',cfg,'parameters',p,'assumptions',{notes},'runs',struct([]));
metrics = struct([]); icRows = struct([]);
runIndex=0;
for trial=1:numel(cfg.files)
    [raw,launch] = readLog(fullfile(cfg.logDir,cfg.files{trial}),cfg.launchIndex);
    relativeTime=raw(:,1)-launch;
    % Unwrap angles before interpolation; retain phi/psi absolute coordinates.
    raw(:,[4 6 8])=unwrap(raw(:,[4 6 8]));
    gammaWrapped=atan2(sin(raw(:,4)),cos(raw(:,4)));
    outside=abs(raw(:,2))>=cfg.stopLimits(1) | abs(raw(:,10))>=cfg.stopLimits(2) | ...
        abs(gammaWrapped)>=cfg.stopLimits(3);
    firstOutside=find(relativeTime>=0 & outside,1);
    validEnd=relativeTime(end);
    if ~isempty(firstOutside)
        assert(firstOutside>1,'Experiment starts outside model validity limits.');
        validEnd=relativeTime(firstOutside-1);
    end
    % Plot measured data independently of the selected simulation IC offsets.
    plotEnd=min(cfg.totalDuration,validEnd);
    assert(plotEnd>0,'No valid measured interval after launch.');
    plotTime=unique([0; relativeTime(relativeTime>0 & relativeTime<plotEnd); plotEnd]);
    plotRows=interp1(relativeTime,raw,plotTime,'linear');
    plotRows(:,4)=atan2(sin(plotRows(:,4)),cos(plotRows(:,4)));
    experiment=struct('file',cfg.files{trial},'time',plotTime, ...
        'signals',displaySigns(telemetrySignals(plotRows,p.R),cfg.signs(trial,:)));
    if trial==1, study.experiments=experiment;
    else, study.experiments(trial)=experiment; end
    for offset=cfg.startOffsets(:)'
        assert(offset>=relativeTime(1) && offset<relativeTime(end),'IC outside recorded time range.');
        row=interp1(relativeTime,raw,offset,'linear');
        % gamma is physically upright near zero, even if unwrap added 2*pi.
        row(4)=atan2(sin(row(4)),cos(row(4)));
        x0=telemetryToState(row,p.R);
        endTime=min(offset+cfg.duration,cfg.totalDuration);
        assert(endTime>offset,'Simulation horizon must end after the requested IC.');
        experimentEnd=min(endTime,validEnd);
        assert(experimentEnd>offset,'No valid experimental comparison interval after the requested IC.');
        tExp=unique([offset; relativeTime(relativeTime>offset & relativeTime<experimentEnd); experimentEnd]);
        % Simulation keeps running beyond the measured comparison window.
        tRequested=unique([offset:.01:endTime endTime])';
        expRows=interp1(relativeTime,raw,tExp,'linear');
        expRows(:,4)=atan2(sin(expRows(:,4)),cos(expRows(:,4)));
        yExp=displaySigns(telemetrySignals(expRows,p.R),cfg.signs(trial,:));
        d.ell=cfg.gains(trial,:);
        rhs=@(t,x) model_rhs(t,x,controller(x,d,p,cfg,trial),p);
        event=@(t,x) stopEvent(t,x,d,p,cfg,trial);
        opts=odeset('RelTol',1e-7,'AbsTol',1e-9,'MaxStep',.005,'Events',event);
        [~,~,command0]=controller(x0,d,p,cfg,trial);
        invalid=find(cfg.stopLimits(:)-abs(x0([7 9 10]))<=0,1);
        if ~isempty(invalid) || (cfg.stopAtCurrentLimit && abs(command0)>=5)
            tSim=offset; X=x0'; eventIndex=4;
            if ~isempty(invalid),eventIndex=invalid;end
        else
            [tSim,X,~,~,eventIndex]=ode45(rhs,tRequested,x0,opts);
        end
        ySim=displaySigns(stateSignals(X,p.R),cfg.signs(trial,:));
        runIndex=runIndex+1;
        run=struct('file',cfg.files{trial},'label',cfg.labels{trial}, ...
            'launchTimestamp',launch,'offset',offset,'initialTelemetry',row, ...
            'x0',x0,'tExperiment',tExp,'experiment',yExp, ...
            'tSimulation',tSim,'X',X,'simulation',ySim,'eventIndex',eventIndex);
        if runIndex==1, study.runs=run;
        else, study.runs(runIndex)=run; end
        keep=tExp<=tSim(end)+1e-10;
        if numel(tSim)>1
            predicted=interp1(tSim,ySim,tExp(keep),'linear');
            rmse=sqrt(mean((predicted-yExp(keep,:)).^2,1));
        else
            rmse=nan(1,6); % a single initial point is not a prediction
        end
        reasons={'theta limit','rod limit','gamma limit','wheel current limit'};
        reason='horizon reached';
        if ~isempty(eventIndex),reason=reasons{eventIndex(end)};
        elseif abs(endTime-cfg.totalDuration)<1e-8
            reason='requested total duration';
        end
        metrics(runIndex).trial=string(cfg.labels{trial});
        metrics(runIndex).offset_s=offset;
        metrics(runIndex).prediction_s=tSim(end)-offset;
        metrics(runIndex).experiment_comparison_end_s=experimentEnd;
        metrics(runIndex).samples_compared=nnz(keep)*(numel(tSim)>1);
        metrics(runIndex).stop_reason=string(reason);
        metrics(runIndex).theta_rmse_deg=rmse(1);
        metrics(runIndex).rod_rmse_mm=rmse(2);
        metrics(runIndex).gamma_rmse_deg=rmse(3);
        metrics(runIndex).speed_rmse_mps=rmse(4);
        metrics(runIndex).yaw_rmse_radps=rmse(5);
        metrics(runIndex).phi_dot_rmse_radps=rmse(6);
        icRows(runIndex).trial=string(cfg.labels{trial});
        icRows(runIndex).offset_s=offset;
        icRows(runIndex).absolute_time_s=launch+offset;
        icRows(runIndex).theta_deg=rad2deg(row(2));
        icRows(runIndex).theta_dot_radps=row(3);
        icRows(runIndex).gamma_deg=rad2deg(row(4));
        icRows(runIndex).gamma_dot_radps=row(5);
        icRows(runIndex).phi_rad=row(6);
        icRows(runIndex).phi_dot_radps=row(7);
        icRows(runIndex).psi_rad=row(8);
        icRows(runIndex).psi_dot_radps=row(9);
        icRows(runIndex).rod_m=row(10);
        icRows(runIndex).rod_dot_mps=row(11);
        assert(norm(stateSignals(x0',p.R)-telemetrySignals(row,p.R),inf)<1e-9, ...
            'Initial state mapping mismatch.');
    end
end
study.metrics=struct2table(metrics); study.initialConditions=struct2table(icRows);
disp(study.initialConditions); disp(study.metrics);
if cfg.showFigures, plotComparison(study); end
if cfg.saveData
    if ~isfolder(cfg.outDir),mkdir(cfg.outDir);end
    save(fullfile(cfg.outDir,'comparison.mat'),'study');
    writetable(study.metrics,fullfile(cfg.outDir,'metrics.csv'));
    writetable(study.initialConditions,fullfile(cfg.outDir,'initial_conditions.csv'));
end
end

function x=telemetryToState(row,R)
% x=[sigma1 sigma2 sigma3 sigma_r sigma_g psi theta phi r gamma xG yG]'.
th=row(2); om=row(9);
x=[row(3); row(7)+om*sin(th); om*cos(th); row(11)-R*row(3); ...
   row(5)+om*sin(th); row(8); th; row(6); row(10); row(4); 0; 0];
end

function y=telemetrySignals(a,R)
y=[rad2deg(a(:,2)) 1000*a(:,10) rad2deg(a(:,4)) R*a(:,7) a(:,9) a(:,7)];
end

function y=stateSignals(x,R)
omega=x(:,3)./cos(x(:,7));
phiDot=x(:,2)-omega.*sin(x(:,7));
y=[rad2deg(x(:,7)) 1000*x(:,9) rad2deg(x(:,10)) R*phiDot omega phiDot];
end

function y=displaySigns(y,signs)
y(:,[1 2 5])=y(:,[1 2 5]).*signs;
end

function [u,raw,wheelCommand]=controller(x,d,p,cfg,trial)
th=x(7); om=x(3)/cos(th); r=x(9); dr=x(4)+p.R*x(1);
re=rodReference(0,d.C0,d,p); rd=re;
if strcmp(cfg.rodModes{trial},'state'),rd=rodReference(th,om,d,p);end
if strcmp(cfg.forceModes{trial},'fixed'),tf=0;of=d.C0;rf=re;
else,tf=th;of=om;rf=r;end
ff=p.mr*(p.R*(d.V_radps+of*sin(tf))*of*cos(tf)+p.g*sin(tf)-rf*of^2*cos(tf)^2);
f=ff+cfg.dampingFF*p.BR*dr-d.ell*[x(1);x(4);r-rd;d.eta*th];
w=-d.Kl*[x(2)-x(3)*tan(th)-d.V_radps;x(5)-x(3)*tan(th);x(10)];
raw=[f;w]; f=max(-27.5,min(27.5,f));
if cfg.cbfEnabled
    lower=-2.3*(120*dr+2000*(r+cfg.cbfLimit));
    upper= 2.3*(-120*dr+2000*(cfg.cbfLimit-r));
    lo=max(lower,-27.5); hi=min(upper,27.5);
    if lo<=hi,f=max(lo,min(hi,f));
    elseif lower>27.5,f=27.5;
    elseif upper < -27.5,f=-27.5;end
end
wheelCommand=max(-15,min(15,w));
u=[f;cfg.motorNmPerCommand*wheelCommand];
end

function r=rodReference(th,om,d,p)
a=p.mr*om^2*sin(th)*cos(th);
b=p.g*p.mr*cos(th)-d.V_radps*p.R*p.mr*om*sin(th)+p.R*p.mr*om^2*cos(2*th);
c=-d.GT*sin(th)-d.V_radps*d.H*om*cos(th)+d.KT*om^2*sin(th)*cos(th);
disc=b*b-4*a*c;
assert(disc>=0 && abs(b+sqrt(disc))>1e-12,'Equilibrium rod branch invalid.');
r=-2*c/(b+sqrt(disc));
end

function [value,terminal,direction]=stopEvent(~,x,d,p,cfg,trial)
value=cfg.stopLimits(:)-abs(x([7 9 10]));
if cfg.stopAtCurrentLimit
    [~,~,w]=controller(x,d,p,cfg,trial);
    value(end+1)=5-abs(w);
end
terminal=ones(size(value)); direction=-ones(size(value));
end

function plotComparison(study)
cfg=study.config;
titles={'Lean angle','Rod position','Pendulum angle','Forward speed','Yaw rate','Wheel angular rate'};
units={'$\theta$ (deg)','$r$ (mm)','$\gamma$ (deg)','$v$ (m/s)','$\dot{\psi}$ (rad/s)','$\dot{\phi}$ (rad/s)'};
colors=lines(numel(cfg.startOffsets));
for trial=1:numel(cfg.files)
    f=figure('Name',['Experiment vs simulation | ' cfg.labels{trial}], ...
        'NumberTitle','off','Color','w','Position',[80+25*trial 60 1150 880]);
    layout=tiledlayout(f,3,2,'TileSpacing','compact','Padding','compact');
    title(layout,{cfg.labels{trial},'Matched measured ICs | dashed = simulation; circles = IC | nominal motor conversion'}, ...
        'Interpreter','none');
    runs=study.runs(strcmp({study.runs.file},cfg.files{trial}));
    for signal=1:6
        ax=nexttile(layout); hold(ax,'on');
        plot(ax,study.experiments(trial).time,study.experiments(trial).signals(:,signal),'k-', ...
            'LineWidth',1.5,'DisplayName','Experiment');
        simulationPlotSign=1;
        if signal==5, simulationPlotSign=cfg.simulationYawPlotSign; end
        for j=1:numel(runs)
            % Reflect changes about this run's measured initial value,
            % preserving the IC even when simulation yaw display is inverted.
            initialValue=runs(j).simulation(1,signal);
            displayed=initialValue+simulationPlotSign*(runs(j).simulation(:,signal)-initialValue);
            plot(ax,runs(j).tSimulation,displayed,'--', ...
                'Color',colors(j,:),'LineWidth',1.4, ...
                'DisplayName',sprintf('Simulation: IC at +%.2f s',runs(j).offset));
            plot(ax,runs(j).offset,displayed(1),'o', ...
                'Color',colors(j,:),'MarkerFaceColor',colors(j,:), ...
                'HandleVisibility','off');
            if numel(runs(j).tSimulation)>1 && ~isempty(runs(j).eventIndex)
                plot(ax,runs(j).tSimulation(end),displayed(end),'x', ...
                    'Color',colors(j,:),'HandleVisibility','off');
            end
        end
        xline(ax,0,':','Launch','HandleVisibility','off');
        heading=titles{signal};
        if signal==5 && simulationPlotSign==-1
            heading='Yaw rate (simulation change from IC inverted for display)';
        end
        title(ax,heading); ylabel(ax,units{signal},'Interpreter','latex');
        xlabel(ax,'Time from launch (s)'); grid(ax,'on');
        xlim(ax,[0 cfg.totalDuration]);
        axtoolbar(ax,{'pan','zoomin','zoomout','restoreview'});
        ax.Interactions=[panInteraction zoomInteraction];
        if signal==1,legend(ax,'Location','best','FontSize',9);end
    end
end
end

function [data,launch]=readLog(path,index)
text=strrep(fileread(path),'\r\n','');
rows=regexp(text,'\r\n|\n|\r','split');
data=zeros(numel(rows),11); count=0; pending=false; launches=[];
for i=1:numel(rows)
    line=strtrim(rows{i});
    if isempty(line)||startsWith(line,'Timestamp'),continue;end
    cmd=regexp(line,'^---\s*CHIP CMD:\s*(.*?)\s*---$','tokens','once');
    if ~isempty(cmd)
        pending=pending||strcmp(strtrim(cmd{1}),'LAUNCH BEGIN');continue;
    end
    fields=strsplit(line,',');
    assert(numel(fields)>=11,'Invalid CSV row: %s:%d',path,i);
    values=str2double(fields(1:11));
    assert(all(isfinite(values)),'Nonfinite CSV row: %s:%d',path,i);
    if count>0,assert(values(1)>data(count,1),'Clock reset/duplicate in %s',path);end
    count=count+1;data(count,:)=values;
    if pending,launches(end+1)=values(1);pending=false;end %#ok<AGROW>
end
assert(~pending && count>=2 && index>=1 && index==fix(index) && index<=numel(launches), ...
    'Missing launch packet or insufficient data: %s',path);
data=data(1:count,:);launch=launches(index);
end
