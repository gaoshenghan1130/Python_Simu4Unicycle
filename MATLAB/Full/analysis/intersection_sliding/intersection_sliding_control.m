function [u,info] = intersection_sliding_control(~,x,d,cfg)
%INTERSECTION_SLIDING_CONTROL Curve force feedback and independent longitudinal LQR.
e=intersection_sliding_errors(x,d);
S=d.C*e;
point_error=x(d.point.shape)-d.point.state(d.point.shape);
point_slide=d.point.C*point_error;
[~,~,force]=intersection_curve(x(7),d);
feedforward=[force;0];
slow=zeros(2,1);
if cfg.position_enable,slow=cfg.tangent_gain*point_slide;end
% Only the force row uses the curve/point feedback. M2 retains longitudinal LQR.
longitudinal=[x(2)-x(3)*tan(x(7))-d.V;x(5)-x(3)*tan(x(7));x(10)];
raw=[force-cfg.normal_gain*S(1)-slow(1);-d.Kl*longitudinal];
limits=[cfg.force_limit;cfg.torque_limit];u=max(-limits,min(limits,raw));
if nargout>1
 info=struct('error',e,'sliding',S,'point_sliding',point_slide, ...
  'raw',raw,'feedforward',feedforward,'point_error',point_error, ...
  'zero_mode_error',d.point.neutral'*point_error);
end
end
