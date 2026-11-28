function figures = plot_controller_gain_heatmaps(report,visible)
%PLOT_CONTROLLER_GAIN_HEATMAPS Exact four-gain grid; no interpolation/projection.
vis='off';if visible,vis='on';end
names=fieldnames(report.controllers)';labels=names;
for k=1:numel(names)
 if strcmp(names{k},'intersection'),labels{k}='Direct intersection';else,labels{k}='Current-state FF';end
end
figures=gobjects(1,numel(names));
values=[];
for c=1:numel(names)
 item=report.controllers.(names{c});
 values=[values;item.summary.overshoot_deg(item.summary.eligible)]; %#ok<AGROW>
end
limits=[0 1];if ~isempty(values),limits=[min(values) max(values)];end
if diff(limits)<1e-8,limits=limits+[-.1 .1];end
for c=1:numel(names)
 item=report.controllers.(names{c});a=item.grid_axes;
 figures(c)=figure('Name',[labels{c} ' four-gain heatmap'], ...
  'Color','w','Visible',vis,'Position',[60+30*c 70+30*c 1650 1400]);
 tl=tiledlayout(figures(c),numel(a{4}),numel(a{3}),'TileSpacing','compact','Padding','compact');
 colormap(figures(c),turbo(256));last=[];
 for i4=numel(a{4}):-1:1
  for i3=1:numel(a{3})
   ax=nexttile(tl);hold(ax,'on');ax.Color=[.83 .83 .83];
   Z=nan(numel(a{2}),numel(a{1}));
   on_slice=abs(item.coordinates(:,3)-a{3}(i3))<1e-10 & ...
    abs(item.coordinates(:,4)-a{4}(i4))<1e-10;
   ids=find(on_slice);
   for n=ids'
    [~,i1]=min(abs(a{1}-item.coordinates(n,1)));
    [~,i2]=min(abs(a{2}-item.coordinates(n,2)));
    if item.summary.eligible(n),Z(i2,i1)=item.summary.overshoot_deg(n);end
   end
   im=imagesc(ax,a{1},a{2},Z);im.AlphaData=isfinite(Z);
   set(ax,'YDir','normal');clim(ax,limits);
   dx=(a{1}(2)-a{1}(1))/2;dy=(a{2}(2)-a{2}(1))/2;
   xlim(ax,[a{1}(1)-dx a{1}(end)+dx]);ylim(ax,[a{2}(1)-dy a{2}(end)+dy]);
   ticks=unique(round(linspace(1,numel(a{1}),3)));xticks(ax,a{1}(ticks));
   ticks=unique(round(linspace(1,numel(a{2}),3)));yticks(ax,a{2}(ticks));
   ax.FontSize=9;
   xlabel(ax,'\alpha_1');ylabel(ax,'\alpha_2');
   title(ax,sprintf('\\alpha_3 = %.2f, \\alpha_4 = %.2f',a{3}(i3),a{4}(i4)));
   if abs(a{3}(i3)-1)<1e-10&&abs(a{4}(i4)-1)<1e-10
    plot(ax,1,1,'wo','MarkerSize',11,'LineWidth',2);
   end
   best=item.coordinates(item.best.candidate,:);
   if abs(best(3)-a{3}(i3))<1e-10&&abs(best(4)-a{4}(i4))<1e-10
    plot(ax,best(1),best(2),'wp','MarkerSize',17,'MarkerFaceColor','k','LineWidth',1.5);
   end
   last=ax;
  end
 end
 cb=colorbar(last);cb.Layout.Tile='east';cb.Label.String='Lean overshoot (deg)';
 if strcmp(names{c},'intersection')
  definition='C_s(:,1:4) = C_{s0}(:,1:4) diag(\alpha_1,...,\alpha_4); columns 5:7 fixed';
 else
  definition='k_i = \alpha_i k_{i0}, i=1,...,4';
 end
 title(tl,{sprintf('%s | %d points | color: overshoot | gray: invalid / not settled',labels{c},height(item.summary)), ...
  definition,'Axes: alpha_1,alpha_2; columns: alpha_3; rows: alpha_4 | circle: original; star: validated best'});
end
end
