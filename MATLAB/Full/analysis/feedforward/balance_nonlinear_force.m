function F = balance_nonlinear_force(theta,Omega,r,d)
%BALANCE_NONLINEAR_FORCE Exact steady-motion force expression at supplied states.
% Current-state FF uses actual r; fixed FF uses the equilibrium rod position.
p=d.p;
F=p.mr.*(p.R.*(d.V+Omega.*sin(theta)).*Omega.*cos(theta) ...
 +p.g.*sin(theta)-r.*Omega.^2.*cos(theta).^2);
end
