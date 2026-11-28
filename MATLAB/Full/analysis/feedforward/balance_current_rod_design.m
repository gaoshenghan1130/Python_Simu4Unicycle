function design = balance_current_rod_design(d,Q_error,rho_force,track_reference_rate)
%BALANCE_CURRENT_ROD_DESIGN LQR for current-state FF AND moving rod reference.
% z=[sigma1;sigma_r;r-R(theta,Omega);eta*(theta-theta_e)].
% Design on the reduced straight-rolling model using the NEW error map.
if nargin<4,track_reference_rate=false;end
validateattributes(Q_error,{'numeric'},{'vector','numel',4,'real','finite','positive'});
validateattributes(rho_force,{'numeric'},{'scalar','real','finite','positive'});
p=d.p;
E=[1 0 0 0 0;0 1 0 0 0; ...
   0 0 1 -d.GT/(p.g*p.mr) -d.H*d.V/(p.g*p.mr); ...
   0 0 0 d.eta 0];
if track_reference_rate
 E(2,1)=p.R-d.GT/(p.g*p.mr)+d.kappa*d.H*d.V/(p.g*p.mr);
end
H=E*d.T;
assert(rcond(H)>1e-10,'Error coordinates are singular on the invariant leaf.');
Af=d.Al+d.Bl*d.f; % current-state force FF is part of the plant for design
Az=(E*Af*d.T)/H;Bz=E*d.Bl;
[K,P,poles]=lqr(Az,Bz,diag(Q_error),rho_force);
assert(all(real(poles)<0),'Current-reference LQR did not stabilize the design model.');
% E removes the neutral equilibrium direction; no input inversion is used.
assert(norm(E*Af-Az*E,'fro')<1e-8,'Error dynamics do not close at straight rolling.');
design=struct('gain',K,'E',E,'Az',Az,'Bz',Bz,'P',P, ...
 'poles',poles,'Q_error',Q_error,'rho_force',rho_force, ...
 'track_reference_rate',track_reference_rate);
end
