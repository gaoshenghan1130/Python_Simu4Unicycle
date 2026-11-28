function g = eigenline_geometry(report)
%EIGENLINE_GEOMETRY Exact equilibrium sheet, F=0 curve, and supplied line.
d=report.design; X=report.X; p=d.p;
yaw=X(:,3)./cos(X(:,7));
omega_extent=max([1.2;1.3*abs(yaw);1.3*abs(X(:,3))]);
omega_extent=min(omega_extent,2);
% Wide overview sampled directly in the displayed coordinates. Using a
% sigma3 grid avoids truncating the yaw axis at large lean angles.
[theta,sigma3]=meshgrid(linspace(-pi/4,pi/4,181),linspace(-3,3,161));
omega=sigma3./cos(theta);
[r,F]=eigenline_reference(theta,omega,d);
g.surface=struct('theta',theta,'omega',omega,'sigma3',sigma3,'r',r,'F',F);
g.overview_limits=struct('theta_deg',[-45 45],'sigma3',[-3 3],'r',[-1 1]);
g.zero_force_surface=eigenline_zero_force_surface(d, ...
    g.overview_limits.theta_deg,g.overview_limits.sigma3,g.overview_limits.r);
% Extend the tangent and exact curve beyond the overview's yaw range.
omega_extent=max(omega_extent,3.6);
alpha=linspace(-omega_extent,omega_extent,301)';
g.line=alpha*d.v0'; g.alpha=alpha;
curve=NaN(numel(alpha),5); forces=NaN(size(alpha)); residuals=forces;
for j=1:numel(alpha)
    om=alpha(j);
    % Select the branch continuously attached to upright straight rolling.
    th=fzero(@(th)free_force(th,om),[-pi/3 pi/3]);
    [rr,ff]=eigenline_reference(th,om,d);
    x=zeros(12,1); x(2)=d.V+om*sin(th); x(3)=om*cos(th);
    x(5)=om*sin(th); x(7)=th; x(9)=rr;
    dx=model_rhs(0,x,[ff;d.ue(2)],p);
    curve(j,:)=[0 0 rr th x(3)]; forces(j)=ff;
    residuals(j)=norm(dx(1:5),inf);
end
assert(max(residuals)<1e-8 && max(abs(forces))<1e-8, ...
    'Sampled F=0 curve is not a full-model relative equilibrium.');
g.free_equilibrium_curve=curve;
g.curve_force=forces; g.curve_residual=residuals;
% Derivative with respect to sigma3 at zero must equal the supplied vector.
step=1e-5;
a=free_state(step); b=free_state(-step);
g.curve_tangent=(a-b)/(a(5)-b(5));
g.tangent_residual=norm(g.curve_tangent-d.v0,inf);
assert(g.tangent_residual<1e-7,'Nonlinear equilibrium curve is not tangent to v0.');
    function F=free_force(th,om)
        [~,F]=eigenline_reference(th,om,d);
    end
    function y=free_state(om)
        th=fzero(@(th)free_force(th,om),[-pi/3 pi/3]);
        rr=eigenline_reference(th,om,d);
        y=[0;0;rr;th;om*cos(th)];
    end
end
