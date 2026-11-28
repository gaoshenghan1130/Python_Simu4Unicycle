function d = intersection_sliding_design(p,cfg,x0)
%INTERSECTION_SLIDING_DESIGN Stable two-input sliding surface for seven errors.
V=cfg.speed/p.R;
Gell=p.g*(p.R*(p.mp+p.mw)+p.h*p.mp);
L=p.JW1+p.R^2*(p.mp+p.mw)+p.R*p.mp*p.h;
c=p.JPz+p.JR+p.JW2;H=L+p.R^2*p.mr;
d=struct('p',p,'V',V,'speed',cfg.speed,'Gell',Gell,'L',L, ...
 'GT',Gell+p.R*p.mr*p.g,'H',H, ...
 'KT',c-p.JPy-p.mp*p.h^2-p.R*p.mp*p.h-H, ...
 'kappa',p.JW1*V/c,'idx',[1 4 9 7 3]);
d.C0=x0(3)+d.kappa*x0(7);
anchor=x0(7);[r,s3,F]=intersection_curve(anchor,d);
x=zeros(12,1);x(2)=V+s3*tan(anchor);x(3)=s3;
x(5)=s3*tan(anchor);x(7)=anchor;x(9)=r;
shape=[1:5 7 9 10];A=zeros(8);h=1e-20;
for j=1:8
 z=x;z(shape(j))=z(shape(j))+1i*h;
 [~,~,ff]=intersection_curve(z(7),d);
 dx=model_rhs(0,z,[ff;0],p);A(:,j)=imag(dx(shape))/h;
end
[~,J]=intersection_sliding_errors(x,d);E=J(:,shape);
G=intersection_input_matrix(x,p);Ae=E*A*pinv(E);Be=E*G(shape,:);
assert(norm(E*A-Ae*E,'fro')<1e-8,'Curve-normal error coordinates are not closed.');
[~,~,~,~,counts]=ctrbf(Ae,Be,eye(7));
assert(sum(counts)==7,'The seven curve-normal errors are not controllable at this anchor.');
[~,P]=lqr(Ae,Be,diag(cfg.Q_surface),diag(cfg.R_surface));
gram=Be'*P*Be;assert(rcond(gram)>1e-12,'Sliding-surface normalization is singular.');
C=gram\(Be'*P);
zero_poles=eig(Ae-Be*C*Ae);
nonzero=zero_poles(abs(zero_poles)>1e-6);
assert(numel(nonzero)==5&&all(real(nonzero)<-1e-7),'Sliding zero dynamics are not stable.');
d.C=C;d.Ae=Ae;d.Be=Be;d.P=P;d.zero_dynamics_poles=nonzero;
% Independent longitudinal LQR, identical to the balancing controller design.
xe=zeros(12,1);xe(2)=V;lon=[2 5 10];Alon=zeros(3);Blon=zeros(3,1);
for j=1:3
 z=xe;z(lon(j))=z(lon(j))+1i*h;
 dx=model_rhs(0,z,[0;0],p);Alon(:,j)=imag(dx(lon))/h;
end
dx=model_rhs(0,xe,[0;1i*h],p);Blon=imag(dx(lon))/h;
d.Kl=lqr(Alon,Blon,diag(cfg.Q_long),cfg.rho_long);
d.longitudinal_poles=eig(Alon-Blon*d.Kl);
% The joint-design zero-dynamics poles above describe the gain construction,
% not a stability certificate for this separated-input controller.
d.anchor_state=x;d.anchor_force=F;d.anchor_theta=anchor;
theta_target=deg2rad(cfg.target_theta_deg);
[r,s3,F]=intersection_curve(theta_target,d);
d.theta_e=theta_target;d.r_e=r;d.omega_e=s3;d.F_e=F;
d.ye=[0;0;r;theta_target;s3];
% Weak point feedback uses the seven controllable shape coordinates.
% It does not independently regulate the remaining neutral coordinate.
goal=zeros(12,1);goal(2)=V+s3*tan(theta_target);goal(3)=s3;
goal(5)=s3*tan(theta_target);goal(7)=theta_target;goal(9)=r;
Ap=zeros(8);Gp=intersection_input_matrix(goal,p);Bp=Gp(shape,:);
for j=1:8
 z=goal;z(shape(j))=z(shape(j))+1i*h;
 dx=model_rhs(0,z,[F;0],p);Ap(:,j)=imag(dx(shape))/h;
end
[~,~,W]=svd([Ap';Bp'],0);neutral=W(:,end);
if neutral(3)<0,neutral=-neutral;end
assert(norm(neutral'*[Ap Bp],inf)<1e-8,'Invalid point-reference zero mode.');
T=null(neutral');
[~,~,~,~,counts]=ctrbf(Ap,Bp,eye(8));
assert(sum(counts)==7,'Expected seven controllable shape directions.');
Bp7=T'*Bp;
[~,Pp]=lqr(T'*Ap*T,Bp7,diag(cfg.Q_point),diag(cfg.R_surface));
Cp=(Bp7'*Pp*Bp7)\(Bp7'*Pp)*T';
Jp=zeros(2,12);Jp(:,shape)=Cp;
d.point=struct('state',goal,'force',F,'shape',shape,'C',Cp,'J',Jp, ...
 'neutral',neutral,'T',T,'A',Ap,'B',Bp);
end
