% Same stored trajectories, replacing Eq.12.10 by Htilde=H-theta*A.
% A=sigma3*(R*mr*r*sec(theta)+(chat-c)*sin(theta)).
% This is an alternative approximate level surface, not an exact invariant.
% Display figures only; do not save PNG or FIG files.
full_root=fileparts(fileparts(mfilename('fullpath')));
addpath(full_root);
cfg=struct('theta0_deg',0,'duration',.001,'speed',1.2, ...
    'rod_stop',Inf,'force_limit',Inf,'lean_limit_deg',89,'body_limit_deg',89, ...
    'plant','full','equilibrium_model','nonlinear','rod_reference','state', ...
    'show_figures',false,'save_figures',false,'save_data',false);
evalc('seed=run_study(''feedforward_comparison'',cfg);');
p=seed.design.p;V=seed.design.V;c=p.JPz+p.JR+p.JW2;
delta=-p.JW1-(p.JPy+p.JPz-p.JPx);
source_dir=fullfile(full_root,'results','higher_order_invariant_backward','forward_backward_3d');
for theta0=[4.1 4.2]
    tag=strrep(sprintf('%.1f',theta0),'.','p');
    fig=openfig(fullfile(source_dir,['theta_' tag '_forward_backward_3d.fig']),'new','invisible');
    % Both cases start with sigma3=r=0, so Htilde0=H0=JW1*V*sin(theta0).
    level=p.JW1*V*sin(deg2rad(theta0));
    axes_all=findall(fig,'Type','axes');
    for k=1:numel(axes_all)
        ax=axes_all(k);
        if ~strcmp(ax.ZLabel.String,'r (m)'),continue;end
        surfaces=findall(ax,'Type','surface');
        for j=1:numel(surfaces)
            q=surfaces(j);
            if ~contains(q.DisplayName,'Eq.12.10'),continue;end
            th=deg2rad(q.XData);r=q.ZData;
            D=(c+p.mr*r.^2).*cos(th)-p.R*p.mr*r.*sin(th);
            Dt=D-th.*(p.R*p.mr*r./cos(th)+delta*sin(th));
            s=(level-p.JW1*V*sin(th))./Dt;
            lim=ylim(ax);s(abs(Dt)<1e-7*c|s<lim(1)|s>lim(2))=NaN;
            q.YData=s;q.DisplayName='Alternative surface: H - theta A = initial value';
            q.FaceColor=[1 .85 .1];q.FaceAlpha=.3;
        end
        if strcmp(ax.Title.String,'Wide view')
            legend(ax,'show','Location','best','FontSize',8);
            curves=findall(ax,'Type','line');
            for j=1:numel(curves)
                q=curves(j);
                if ~(startsWith(q.DisplayName,'Forward time')||startsWith(q.DisplayName,'Backward time')),continue;end
                th=deg2rad(q.XData);s=q.YData;r=q.ZData;
                H=s.*((c+p.mr*r.^2).*cos(th)-p.R*p.mr*r.*sin(th))+p.JW1*V*sin(th);
                Ht=H-th.*s.*(p.R*p.mr*r./cos(th)+delta*sin(th));
                fprintf('IC %.1f, %s: max |H-H0|/c %.6g; max |Htilde-Htilde0|/c %.6g rad/s\n', ...
                    theta0,q.DisplayName,max(abs(H-level))/c,max(abs(Ht-level))/c);
            end
        end
    end
    sgtitle(fig,sprintf('Initial lean %.1f deg | unchanged trajectories | yellow: H - theta A = initial value',theta0));
    fig.Name=sprintf('Alternative theta surface: IC %.1f deg',theta0);
    fig.Visible='on';
    drawnow;
end
