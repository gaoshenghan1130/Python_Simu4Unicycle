function test_eigenline_controller()
% Verify the supplied eigenvector, quotient feedback, and full-model response.
root=fileparts(fileparts(mfilename('fullpath')));
addpath(root,fullfile(root,'config'),fullfile(root,'model'), ...
    fullfile(root,'analysis','eigenline'));
p=model_parameters(); p.BR=6.5;
for speed=[0.5 1.2 2.375]
    d=eigenline_design(speed,p,[2 2 200 20],.01,[1 1 5],.1);
    assert(norm(d.Al*d.v0,inf)<1e-10);
    assert(norm(d.E*d.v0,inf)<1e-12);
    assert(norm(d.E*d.Af-d.Ae*d.E,'fro')<1e-9);
    assert(max(real(d.poles))<0);
    [u,z]=eigenline_control(d.xe,d,[27.5;15]);
    assert(norm(u-d.ue,inf)<1e-12 && norm(z,inf)<1e-12);
    x=d.xe; x(d.idx)=.2*d.v0;
    [~,z]=eigenline_control(x,d,[27.5;15]);
    assert(norm(z,inf)<1e-12);
    % Check the actual nonlinear feedback Jacobian, including feedforward.
    h=1e-6; J=zeros(5);
    for j=1:5
        xp=d.xe; xm=d.xe; xp(d.idx(j))=h; xm(d.idx(j))=-h;
        up=eigenline_control(xp,d,[27.5;15]);
        um=eigenline_control(xm,d,[27.5;15]);
        fp=model_rhs(0,xp,up,p); fm=model_rhs(0,xm,um,p);
        J(:,j)=(fp(d.idx)-fm(d.idx))/(2*h);
    end
    expected=d.Al+d.Bl*(d.ff-d.K*d.E);
    assert(norm(J-expected,'fro')/max(1,norm(expected,'fro'))<1e-7);
end
% Keep the original pure-lean symmetry fixture independent of study defaults.
cfg=struct('show_figures',false,'duration',30,'rod0',0,'yaw_rate0',0);
a=run_study('eigenline_manifold',cfg);
cfg.theta0_deg=-1.5;
b=run_study('eigenline_manifold',cfg);
for result={a,b}
    r=result{1};
    assert(r.metrics.completed && isempty(r.event_time));
    assert(r.metrics.final_error_norm<.01*r.metrics.initial_error_norm);
    assert(r.metrics.max_force_N<=27.5 && r.metrics.max_torque_Nm<=15);
    assert(r.geometry.tangent_residual<1e-7);
    assert(max(r.geometry.curve_residual)<1e-8);
    s=r.geometry.zero_force_surface;
    assert(max(abs(s.force_residual(s.valid)))<1e-8);
    % The singular graph r=f(theta,sigma3) at sigma3=0 must still
    % include the entire theta=sigma3=0 rod-position line.
    zero=find(abs(s.sigma3(1,:))<1e-14,1);
    assert(~isempty(zero) && all(s.valid(:,zero)));
    assert(max(abs(s.theta(:,zero)))<1e-12);
    assert(isempty(r.figures));
end
assert(norm(a.X(:,a.design.idx)+b.X(:,b.design.idx),'fro')<1e-7);
% Default initial rod position and yaw are independent of the equilibrium
% surface. The study must preserve them rather than project the state.
r=run_study('eigenline_manifold',struct('show_figures',false));
assert(abs(r.initial_state(9)-.02)<1e-12);
assert(abs(r.initial_state(7)-deg2rad(1.5))<1e-12);
assert(abs(r.initial_state(3)/cos(r.initial_state(7))-.05)<1e-12);
assert(abs(r.metrics.initial_sheet_rod_error_m)>1e-4);
assert(r.metrics.completed && r.metrics.final_error_norm<.1*r.metrics.initial_error_norm);
% A supplied complete state overrides all convenience initial coordinates.
cfg=struct('show_figures',false,'duration',.02,'initial_state',r.initial_state);
cfg.initial_state(1)=.01; cfg.initial_state(4)=.02;
custom=run_study('eigenline_manifold',cfg);
assert(isequal(custom.initial_state,cfg.initial_state));
assert(norm(custom.X(1,:)'-cfg.initial_state,inf)<1e-12);
fprintf('Eigenvector, feedback Jacobian, exact curve, +/- lean and limits checks passed.\n');
end
