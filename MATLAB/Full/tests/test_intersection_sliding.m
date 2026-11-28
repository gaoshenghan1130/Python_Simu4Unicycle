function test_intersection_sliding(full_run)
% Verify exact geometry, Jacobians, autonomy, and the target equilibrium.
if nargin<1,full_run=false;end
root=fileparts(fileparts(mfilename('fullpath')));addpath(root);
s=run_study('intersection_sliding',struct('show_figures',false, ...
 'position_enable',false,'duration',.01));
d=s.design;cfg=s.config;
for theta=[-.05 0 .03 .08]
 [r,s3,F,dr]=intersection_curve(theta,d);
 x=zeros(12,1);x(2)=d.V+s3*tan(theta);x(3)=s3;
 x(5)=s3*tan(theta);x(7)=theta;x(9)=r;
 dx=model_rhs(0,x,[F;0],d.p);
 assert(norm(dx([1:5 7 9 10]),inf)<1e-9);
 assert(abs(s3+d.kappa*theta-d.C0)<1e-12);
 h=1e-6;rp=intersection_curve(theta+h,d);rm=intersection_curve(theta-h,d);
 assert(abs(dr-(rp-rm)/(2*h))<1e-7);
end
x=d.anchor_state;x(7)=x(7)+.001;x(9)=x(9)+.0001;
G=intersection_input_matrix(x,d.p);u=[.7;-.03];
assert(norm(model_rhs(0,x,u,d.p)-model_rhs(0,x,[0;0],d.p)-G*u,inf)<1e-10);
[~,J]=intersection_sliding_errors(x,d);numeric=zeros(7,12);h=1e-6;
for j=1:12
 xp=x;xm=x;xp(j)=xp(j)+h;xm(j)=xm(j)-h;
 numeric(:,j)=(intersection_sliding_errors(xp,d)-intersection_sliding_errors(xm,d))/(2*h);
end
assert(norm(J-numeric,inf)<1e-7);
for positioning=[false true]
 cfg.position_enable=positioning;
 [u,info]=intersection_sliding_control(0,x,d,cfg);
 assert(all(abs(info.raw)<[cfg.force_limit;cfg.torque_limit]));
 longitudinal=[x(2)-x(3)*tan(x(7))-d.V;x(5)-x(3)*tan(x(7));x(10)];
 assert(abs(info.raw(2)+d.Kl*longitudinal)<1e-12);
 altered=d;altered.C(2,:)=1e6;altered.point.C(2,:)=1e6;
 [~,other]=intersection_sliding_control(0,x,altered,cfg);
 assert(norm(info.raw-other.raw,inf)<1e-12);
 % The controller is autonomous: identical state, identical input at any time.
 ulate=intersection_sliding_control(100,x,d,cfg);
 assert(norm(u-ulate,inf)<1e-12);

end
cfg.position_enable=true;
[u,info]=intersection_sliding_control(0,d.point.state,d,cfg);
assert(norm(info.sliding,inf)<1e-12&&norm(u-[d.point.force;0],inf)<1e-9);
if full_run
 report=run_study('intersection_sliding',struct('show_figures',false));
 assert(report.metrics.completed&&report.metrics.saturation_fraction==0);
 assert(abs(report.metrics.final_plane_residual)<1e-3);
 assert(abs(report.metrics.final_curve_error_m)<1e-4);
end
fprintf('PASS: explicit intersection, autonomous direct feedback, and target equilibrium.\n');
end
