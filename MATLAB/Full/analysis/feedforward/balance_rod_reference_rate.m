function [r_ref,rdot_ref,gradient,sigma3_dot] = balance_rod_reference_rate(x,d)
%BALANCE_ROD_REFERENCE_RATE Nonlinear equilibrium-reference derivative.
% Reference R(theta,sigma3) is differentiated analytically. sigma3_dot uses
% the nonlinear gamma=0, phi_dot=V reduced yaw equation, NOT the full plant
% acceleration. This avoids an implicit force loop when gamma is nonzero.
p=d.p;theta=x(7);s=x(3);r=x(9);t=tan(theta);sec2=1/cos(theta)^2;
r_ref=eigenline_reference(theta,s/cos(theta),d);
a=p.mr*s^2*t;
b=p.g*p.mr*cos(theta)-d.V*p.R*p.mr*s*t+p.R*p.mr*s^2*(1-t^2);
at=p.mr*s^2*sec2;
bt=-p.g*p.mr*sin(theta)-d.V*p.R*p.mr*s*sec2-2*p.R*p.mr*s^2*t*sec2;
dt=-d.GT*cos(theta)+d.KT*s^2*sec2;
as=2*p.mr*s*t;
bs=-d.V*p.R*p.mr*t+2*p.R*p.mr*s*(1-t^2);
ds=-d.V*d.H+2*d.KT*s*t;
gradient=-[at*r_ref^2+bt*r_ref+dt,as*r_ref^2+bs*r_ref+ds]/(2*a*r_ref+b);
% Row 3 of M*dsigma+c=0, with sigma2=V+s*tan(theta),
% sigma_g=s*tan(theta), gamma=0 and dot(sigma2)=dot(s)*tan(theta)+s*sec2*dot(theta).
c=p.JPz+p.JR+p.JW2+p.mr*r^2;
D=c-p.R*p.mr*r*t;
c3=p.JW1*x(1)*(d.V+s*t)+2*p.mr*r*s*x(4) ...
   +x(1)*s*(p.R*p.mr*r-c*t)+x(1)*s*t*(-p.JPx+p.JPy+p.JPz);
sigma3_dot=(p.R*p.mr*r*s*sec2*x(1)-c3)/D;
rdot_ref=gradient*[x(1);sigma3_dot];
end
