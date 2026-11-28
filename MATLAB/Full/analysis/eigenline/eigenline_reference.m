function [r,F] = eigenline_reference(theta,omega,d)
%EIGENLINE_REFERENCE Existing gamma=0, fixed-phi-dot equilibrium sheet.
% Same small-root branch and force feedforward as equilibrium_balance.
% theta and omega may be arrays of matching size (or scalars).
p=d.p; V=d.V;
aa=p.mr.*omega.^2.*sin(theta).*cos(theta);
bb=p.g*p.mr.*cos(theta)-V*p.R*p.mr.*omega.*sin(theta) ...
    +p.R*p.mr.*omega.^2.*cos(2*theta);
cc=-d.GT.*sin(theta)-V*d.H.*omega.*cos(theta) ...
    +d.KT.*omega.^2.*sin(theta).*cos(theta);
disc=bb.^2-4*aa.*cc;
assert(all(real(disc(:))>=0),'No real equilibrium-sheet root in this domain.');
r=-2*cc./(bb+sqrt(disc));
F=p.mr.*(p.R.*(V+omega.*sin(theta)).*omega.*cos(theta) ...
    +p.g.*sin(theta)-r.*omega.^2.*cos(theta).^2);
end
