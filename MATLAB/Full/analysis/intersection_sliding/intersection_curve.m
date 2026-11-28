function [r,sigma3,F,dr] = intersection_curve(theta,d)
%INTERSECTION_CURVE Explicit blue-surface / original-yellow-plane intersection.
% Parameter theta is in radians. All outputs use the same fixed V and C0.
sigma3=d.C0-d.kappa*theta;
[r,F]=eigenline_reference(theta,sigma3./cos(theta),d);
if nargout>3
 h=1e-20;z=theta+1i*h;
 rr=eigenline_reference(z,(d.C0-d.kappa*z)./cos(z),d);
 dr=imag(rr)/h;
end
end
