function [u,raw,ff,z] = balance_feedforward_control(x,d,mode,cfg)
%BALANCE_FEEDFORWARD_CONTROL Fixed or current-state equilibrium references.
p=d.p;
z=[x(1);x(4);x(9)-d.r_e;d.eta*(x(7)-d.theta_e)];
if strcmp(mode,'fixed')
 Fff=d.F_e;
elseif strcmp(mode,'state')
 if strcmp(cfg.equilibrium_model,'nonlinear')
  Fff=balance_nonlinear_force(x(7),x(3)/cos(x(7)),x(9),d);
 else
  rate=x(3);
  if strcmp(cfg.current_rate,'yaw_rate'),rate=rate/cos(x(7));end
  Fff=p.mr*(p.g*x(7)+p.R*d.V*rate);
 end
elseif strcmp(mode,'eigenline')
 z=d.eigenline.E*(x(d.idx)-d.ye);
 Fff=p.mr*(p.g*x(7)+p.R*d.V*x(3));
elseif strcmp(mode,'intersection')
 if strcmp(cfg.plant,'full')
  [r_ref,Fff]=eigenline_reference(x(7),x(3)/cos(x(7)),d);
 else
  r_ref=(d.GT*x(7)+d.H*d.V*x(3))/(p.g*p.mr);
  Fff=p.mr*(p.g*x(7)+p.R*d.V*x(3));
 end
 z=[x(1);x(4);x(9)-r_ref;0];
else
 error('Unknown feedforward mode: %s',mode);
end
if ismember(mode,{'fixed','state'})&&strcmp(cfg.rod_reference,'state')
 if strcmp(cfg.equilibrium_model,'nonlinear')
  r_ref=eigenline_reference(x(7),x(3)/cos(x(7)),d);
 else
  rate=x(3);
  if strcmp(cfg.current_rate,'yaw_rate'),rate=rate/cos(x(7));end
  r_ref=(d.GT*x(7)+d.H*d.V*rate)/(p.g*p.mr);
 end
 z(3)=x(9)-r_ref;
 if isfield(cfg,'track_rod_reference_rate')&&cfg.track_rod_reference_rate
  [~,rdot_ref]=balance_rod_reference_rate(x,d);
  z(2)=x(4)+p.R*x(1)-rdot_ref;
 end
end
longitudinal=[x(2)-x(3)*tan(x(7))-d.V;x(5)-x(3)*tan(x(7));x(10)];
if strcmp(cfg.plant,'linear'),longitudinal=[x(2)-d.V;x(5);x(10)];end
feedback=d.ell*z;
if ismember(mode,{'fixed','state'})&&isfield(cfg,'theta_cubic_gain')
 % Keep z(4) as the linear theta error for diagnostics; add cubic separately.
 e_theta=x(7)-d.theta_e;
 feedback=feedback+d.eta*d.ell(4)*cfg.theta_cubic_gain*e_theta^3;
end
if strcmp(mode,'eigenline'),feedback=d.eigenline.K*z;end
if strcmp(mode,'intersection'),feedback=d.sheet.K*z(1:3);end
ff=[Fff;p.BP*d.V];raw=ff-[feedback;d.Kl*longitudinal];
limits=[cfg.force_limit;cfg.torque_limit];u=max(-limits,min(limits,raw));
end
