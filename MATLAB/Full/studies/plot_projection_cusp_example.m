% A regular smooth space curve can have a cusp in its planar projection.
% Red: t<0; blue: t>0. Save this illustration as FIG and PNG.
time_limit=1;
save_figures=true;
show_figures=true;
full_root=fileparts(fileparts(mfilename('fullpath')));
output_dir=fullfile(full_root,'results','projection_cusp_example');
tneg=linspace(-time_limit,0,601);tpos=linspace(0,time_limit,601);
vis='off';if show_figures,vis='on';end
fig=figure('Color','w','Visible',vis,'Position',[70 70 1300 580], ...
    'Name','Smooth 3D trajectory and cusp in its 2D projection');
tl=tiledlayout(fig,1,2,'TileSpacing','compact','Padding','compact');
blue=[.05 .3 .85];red=[.85 .15 .1];
ax=nexttile(tl);hold(ax,'on');grid(ax,'on');
plot3(ax,tneg.^2,tneg.^3,tneg,'Color',red,'LineWidth',2.5,'DisplayName','t < 0');
plot3(ax,tpos.^2,tpos.^3,tpos,'Color',blue,'LineWidth',2.5,'DisplayName','t > 0');
plot3(ax,0,0,0,'ko','MarkerFaceColor','k','MarkerSize',7,'DisplayName','t = 0');
% The full-space tangent at zero is (0,0,1), hence is nonzero.
plot3(ax,[0 0],[0 0],[-.4 .4],'k--','LineWidth',1.2,'DisplayName','Tangent at t = 0');
xlabel(ax,'x = t^2');ylabel(ax,'y = t^3');zlabel(ax,'z = t');
title(ax,{'Smooth 3D curve: (t^2, t^3, t)', ...
    'Velocity at t = 0: (0, 0, 1)'});
axis(ax,'equal');view(ax,[-48 23]);legend(ax,'Location','best');
ax=nexttile(tl);hold(ax,'on');grid(ax,'on');
plot(ax,tneg.^2,tneg.^3,'Color',red,'LineWidth',2.5,'DisplayName','t < 0');
plot(ax,tpos.^2,tpos.^3,'Color',blue,'LineWidth',2.5,'DisplayName','t > 0');
plot(ax,0,0,'ko','MarkerFaceColor','k','MarkerSize',7,'DisplayName','t = 0: cusp');
xlabel(ax,'x = t^2');ylabel(ax,'y = t^3');
title(ax,{'2D projection: (t^2, t^3)', ...
    'Projected velocity at t = 0: (0, 0)'});
axis(ax,'equal');xlim(ax,[-.08 1.08]*time_limit^2);
ylim(ax,[-1.1 1.1]*time_limit^3);
legend(ax,'Location','best');
sgtitle(fig,'Projection can create a cusp even when the original trajectory is smooth');
if save_figures
    if ~isfolder(output_dir),mkdir(output_dir);end
    savefig(fig,fullfile(output_dir,'smooth_3d_projected_cusp.fig'));
    exportgraphics(fig,fullfile(output_dir,'smooth_3d_projected_cusp.png'),'Resolution',180);
end
