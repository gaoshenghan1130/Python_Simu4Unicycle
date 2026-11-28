function [u,z,raw,uff] = eigenline_control(x,d,limits)
%EIGENLINE_CONTROL Previous nonlinear feedforward plus eigenline-error LQR.
theta=x(7); omega=x(3)/cos(theta);
z=d.E*x(d.idx);
[~,Fff]=eigenline_reference(theta,omega,d);
uff=[Fff;d.ue(2)];
longitudinal=[x(2)-x(3)*tan(theta)-d.V; ...
    x(5)-x(3)*tan(theta);x(10)];
raw=uff-[d.K*z;d.Kl*longitudinal];
u=max(-limits(:),min(limits(:),raw));
end
