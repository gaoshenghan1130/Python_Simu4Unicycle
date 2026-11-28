function figures = plot_eigenline_lqr_state_space(study,show_figures)
% Keep the original manifold surfaces, invariant and eigenvector plots,
% adding the full-model LQR trajectory to both 3D views and lean-yaw view.
if nargin<2,show_figures=true;end
figures=gobjects(1,numel(study.cases));
for j=1:numel(study.cases)
    c=study.cases{j};
    overlay=c.full_lqr;
    overlay.target_state=c.full_design.xe;
    overlay.target_mode=c.full_design.target_mode;
    views=plot_eigenline_manifold(c.eigenline,false,overlay);
    close(views([1 3]));figures(j)=views(2);
    figures(j).Name=sprintf('Manifold comparison: %s, BR=%g',c.scenario,c.damping);
    if show_figures,figures(j).Visible='on';end
end
end
