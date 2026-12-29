function [value,residual] = rearranged_invariant_forms(X,d,dx)
% Columns: sigma3/product form, theta integrating-factor form, rod form.
% The theta column matches the latest LaTeX: mu*sigma3+integral(mu*q).
% V0=d.V is held fixed; residual uses actual full-model state derivatives.
% Full-model chain rule; fixed weights may be applied to both outputs.
if nargin<3,dx=[];end
p=d.p;c=p.JPz+p.JR+p.JW2;
t=X(:,7);s=X(:,3);r=X(:,9);sn=sin(t);cs=cos(t);
H=(s.*((c+p.mr*r.^2).*cs-p.R*p.mr*r.*sn)+p.JW1*d.V*sn)/c;
C=p.R*p.mr*r.*s.*sn/c;
if isempty(dx)
    theta=rod_parameter_invariant(X,d);theta_dot=[];
else
    [theta,theta_dot]=rod_parameter_invariant(X,d,dx);
end
value=[H theta H+C];residual=[];
if isempty(dx),return;end
Ht=(p.JW1*d.V*cs-s.*((c+p.mr*r.^2).*sn+p.R*p.mr*r.*cs))/c;
Hr=s.*(2*p.mr*r.*cs-p.R*p.mr*sn)/c;
Hs=((c+p.mr*r.^2).*cs-p.R*p.mr*r.*sn)/c;
Hd=Ht.*dx(:,7)+Hr.*dx(:,9)+Hs.*dx(:,3);
Cd=p.R*p.mr/c*(r.*s.*cs.*dx(:,7)+s.*sn.*dx(:,9)+r.*sn.*dx(:,3));
residual=[Hd theta_dot Hd+Cd];
end
