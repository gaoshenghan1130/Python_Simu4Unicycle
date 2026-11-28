function d = balance_feedforward_design(p,cfg,x0)
%BALANCE_FEEDFORWARD_DESIGN Four-state balancing LQR in the supplied formula.
V=cfg.speed/p.R;xe=zeros(12,1);xe(2)=V;ue=[0;p.BP*V];
A=zeros(12);B=zeros(12,2);h=1e-20;
for j=1:12,z=xe;z(j)=z(j)+1i*h;dx=model_rhs(0,z,ue,p);A(:,j)=imag(dx)/h;end
for j=1:2,z=ue;z(j)=z(j)+1i*h;dx=model_rhs(0,xe,z,p);B(:,j)=imag(dx)/h;end
idx=[1 4 9 7 3];Al=A(idx,idx);Bl=B(idx,1);
c=p.JPz+p.JR+p.JW2;kappa=p.JW1*V/c;eta=sqrt(1+kappa^2);
T=[1 0 0 0;0 1 0 0;0 0 1 0;0 0 0 1/eta;0 0 0 -kappa/eta];
Q=diag(cfg.Q_balance);Ac=T'*Al*T;Bc=T'*Bl;
[ell,P]=lqr(Ac,Bc,T'*Q*T,cfg.rho_force);
Gell=p.g*(p.R*(p.mp+p.mw)+p.h*p.mp);
L=p.JW1+p.R^2*(p.mp+p.mw)+p.R*p.mp*p.h;
GT=Gell+p.R*p.mr*p.g;H=L+p.R^2*p.mr;
KT=c-p.JPy-p.mp*p.h^2-p.R*p.mp*p.h-H;
theta_e=deg2rad(cfg.theta_target_deg);
C0=x0(3)+kappa*x0(7);omega_e=C0-kappa*theta_e;
r_e=(GT*theta_e+H*V*omega_e)/(p.g*p.mr);
F_e=p.mr*(p.g*theta_e+p.R*V*omega_e);
ye=[0;0;r_e;theta_e;omega_e];
assert(norm(Al*ye+Bl*F_e,inf)<1e-9);
w=[0;0;0;kappa;1];assert(abs(w'*(x0(idx)-ye))<1e-12);
% The posted simplified formula has K5=[ell1 ell2 ell3 eta*ell4 0].
% It agrees with ell*T' on the compatible linear invariant leaf.
K5=[ell(1:3) eta*ell(4) 0];
f=[0 0 0 p.mr*p.g p.mr*p.R*V];
fixed_matrix=T'*(Al-Bl*K5)*T;
state_matrix=T'*(Al+Bl*f-Bl*K5)*T;
assert(norm(fixed_matrix-(Ac-Bc*ell),'fro')<1e-9);
assert(all(real(eig(fixed_matrix))<0));
lon=[2 5 10];Kl=lqr(A(lon,lon),B(lon,2),diag(cfg.Q_long),cfg.rho_long);
v0=[0;0;V*(p.g*L-p.R*Gell)/(p.g^2*p.mr);-p.R*V/p.g;1];
d=struct('p',p,'V',V,'speed',cfg.speed,'A',A,'B',B,'Al',Al,'Bl',Bl, ...
 'idx',idx,'T',T,'ell',ell,'Kl',Kl,'P',P,'K5',K5,'f',f,'kappa',kappa, ...
 'eta',eta,'GT',GT,'H',H,'KT',KT,'Gell',Gell,'L',L,'w',w,'v0',v0, ...
 'xe',xe,'ue',ue,'ye',ye,'theta_e',theta_e,'omega_e',omega_e,'r_e',r_e,'F_e',F_e, ...
 'C0',C0,'fixed_poles',eig(fixed_matrix),'state_poles',eig(state_matrix), ...
 'fixed_matrix',fixed_matrix,'state_matrix',state_matrix, ...
 'lean_gain_change',p.mr*(p.g-p.R*V*kappa));
% Exact nonlinear target; the linear invariant selects sigma3e only.
d.Omega_e=d.omega_e/cos(d.theta_e);
if strcmp(cfg.equilibrium_model,'nonlinear')
 [d.r_e,d.F_e]=eigenline_reference(d.theta_e,d.Omega_e,d);
 d.ye(3)=d.r_e;
end
if strcmp(cfg.comparison,'reduced_eigenline')
 d.eigenline=eigenline_design(cfg.speed,p,cfg.Q_eigenline,cfg.rho_eigenline,cfg.Q_long,cfg.rho_long);
 assert(abs(d.w'*d.v0)>1e-8,'The affine line is not transverse to the invariant plane.');
end
if cfg.include_intersection
 % Kernel is the tangent plane of the equilibrium sheet, not span(v0).
 E=[1 0 0 0 0;0 1 0 0 0;0 0 1 -GT/(p.g*p.mr) -H*V/(p.g*p.mr)];
 Af=Al+Bl*f;Ae=E*Af*pinv(E);Be=E*Bl;
 assert(norm(E*Af-Ae*E,'fro')<1e-8,'Sheet errors are not closed.');
 K=lqr(Ae,Be,diag(cfg.Q_intersection),cfg.rho_intersection);
 d.sheet=struct('E',E,'Ae',Ae,'Be',Be,'K',K,'poles',eig(Ae-Be*K));
 assert(all(real(d.sheet.poles)<0),'Sheet transverse design is unstable.');
end
end
