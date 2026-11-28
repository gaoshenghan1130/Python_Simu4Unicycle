% Plot Eq.12.9 residual and accumulated Eq.12.10 level drift versus time.
% Reuse 'study' from export_forward_backward_3d in this workspace if available.
% Otherwise re-simulate the two original cases. Display only; do not save.
recompute=false;               % Set true to rerun with the 3D script's parameters
show_figures=true;
study_file=fullfile(fileparts(mfilename('fullpath')),'export_forward_backward_3d.m');
if recompute||~exist('study','var')||~isfield(study,'cases') ...
        ||isempty(study.cases)||~isfield(study.cases{1}.runs,'backward')
    run(study_file);
    close(study.figures);      % This script displays only the residual figures
end
residual_figures=gobjects(1,numel(study.cases));
vis='off';if show_figures,vis='on';end
for n=1:numel(study.cases)
    item=study.cases{n};theta0=rad2deg(item.initial_state(7));
    p=item.design.p;c=p.JPz+p.JR+p.JW2;
    fig=figure('Visible',vis,'Color','w','Position',[70 70 1350 820], ...
        'Name',sprintf('Eq.12.9 residual: IC %.1f deg',theta0));
    tl=tiledlayout(fig,2,2,'TileSpacing','compact','Padding','compact');
    title(tl,sprintf('Initial lean %.1f deg | residual and accumulated drift | Eq.12.9 / Eq.12.10',theta0));
    modes={'forward','backward'};colors=[.05 .3 .85;.85 .15 .1];
    for j=1:2
        q=item.runs.(modes{j});a=q.candidate;
        ax=nexttile(tl,j);hold(ax,'on');grid(ax,'on');
        % Reduced-model residual in Eq.12.9; actual full-plant dH/dt also shown.
        plot(ax,q.t,a.reduced_Hdot/c,'Color',colors(j,:),'LineWidth',1.8, ...
            'DisplayName','Eq.12.9 RHS / c');
        plot(ax,q.t,a.full_Hdot/c,'k--','LineWidth',1.1, ...
            'DisplayName','Actual full-model d(H/c)/dt');
        yline(ax,0,'k:','HandleVisibility','off');
        xlabel(ax,'Physical time t (s)');ylabel(ax,'Normalized residual (rad/s^2)');
        title(ax,sprintf('%s time | stop at t = %.4g s',modes{j},q.t(end)));
        legend(ax,'Location','best');
        ax=nexttile(tl,j+2);hold(ax,'on');grid(ax,'on');
        plot(ax,q.t,q.nonlinear_residual,'Color',colors(j,:),'LineWidth',1.8, ...
            'DisplayName','Eq.12.10: (H(t)-H(0))/c');
        plot(ax,q.t,q.linear_residual,'--','Color',[.5 .5 .5],'LineWidth',1.2, ...
            'DisplayName','Linear: sigma_3 + kappa theta - C_0');
        yline(ax,0,'k:','HandleVisibility','off');
        xlabel(ax,'Physical time t (s)');ylabel(ax,'Normalized level drift (rad/s)');
        title(ax,'Accumulated drift');legend(ax,'Location','best');
        fprintf('IC %.1f %s: max Eq12.9 residual/c %.6g rad/s^2; actual %.6g rad/s^2; max drift %.6g rad/s\n', ...
            theta0,modes{j},max(abs(a.reduced_Hdot))/c,max(abs(a.full_Hdot))/c,max(abs(q.nonlinear_residual)));
    end
    residual_figures(n)=fig;
end
