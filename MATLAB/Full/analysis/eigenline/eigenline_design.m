function d = eigenline_design(speed,p,Q,rho,Qlon,rhoLon)
%EIGENLINE_DESIGN Stabilize the four errors transverse to the supplied v0.
% y=[sigma1;sigma_r;r;theta;sigma3], V=speed/R in rad/s.
validateattributes(speed,{'numeric'},{'scalar','real','finite','positive'});
validateattributes(Q,{'numeric'},{'vector','numel',4,'real','finite','positive'});
validateattributes(rho,{'numeric'},{'scalar','real','finite','positive'});
validateattributes(Qlon,{'numeric'},{'vector','numel',3,'real','finite','positive'});
validateattributes(rhoLon,{'numeric'},{'scalar','real','finite','positive'});
x=zeros(12,1); V=speed/p.R; x(2)=V; u=[0;p.BP*V];
A=zeros(12); B=zeros(12,2); h=1e-20;
for j=1:12
    z=x; z(j)=z(j)+1i*h; dx=model_rhs(0,z,u,p); A(:,j)=imag(dx)/h;
end
for j=1:2
    z=u; z(j)=z(j)+1i*h; dx=model_rhs(0,x,z,p); B(:,j)=imag(dx)/h;
end
Gell=p.g*(p.R*(p.mp+p.mw)+p.h*p.mp);
L=p.JW1+p.R^2*(p.mp+p.mw)+p.R*p.mp*p.h;
v0=[0;0;V*(p.g*L-p.R*Gell)/(p.g^2*p.mr);-p.R*V/p.g;1];
idx=[1 4 9 7 3]; Al=A(idx,idx); Bl=B(idx,1);
% Kernel(E)=span(v0). No feedback along the line is introduced.
E=[1 0 0 0 0;0 1 0 0 0;0 0 1 0 -v0(3);0 0 0 1 -v0(4)];
ff=[0 0 0 p.mr*p.g p.mr*p.R*V];
Af=Al+Bl*ff;
assert(norm(Al*v0,inf)<1e-9,'v0 is not a zero right eigenvector of this model.');
assert(norm(E*v0,inf)<1e-12 && abs(ff*v0)<1e-10);
Ae=E*Af*pinv(E); Be=E*Bl;
assert(norm(E*Af-Ae*E,'fro')<1e-8,'Transverse coordinates are not closed.');
% At the critical speed the neutral direction collides with the controlled
% subspace. Reject an uncontrollable quotient rather than hiding a zero pole.
C=ctrb(Ae,Be); sv=svd(C);
assert(sv(end)>1e-10*sv(1), ...
    'Eigenline transverse pair is uncontrollable/ill-conditioned at this speed.');
K=lqr(Ae,Be,diag(Q),rho);
lon=[2 5 10]; Kl=lqr(A(lon,lon),B(lon,2),diag(Qlon),rhoLon);
poles=eig(Ae-Be*K);
assert(all(real(poles)<-1e-7),'Transverse LQR is not stable.');
c=p.JPz+p.JR+p.JW2; b=p.R*p.mp*p.h;
GT=Gell+p.mr*p.g*p.R; H=L+p.mr*p.R^2;
KT=c-p.JPy-p.mp*p.h^2-b-H;
w=[0;0;0;p.JW1*V/c;1]; % w'*y is the linear conserved quantity.
d=struct('p',p,'speed',speed,'V',V,'Gell',Gell,'L',L,'GT',GT, ...
    'H',H,'KT',KT,'v0',v0,'idx',idx,'E',E,'Al',Al,'Bl',Bl, ...
    'A',A,'B',B,'Ae',Ae,'Be',Be,'Af',Af,'ff',ff,'K',K,'Kl',Kl, ...
    'xe',x,'ue',u,'poles',poles,'w',w,'neutral_pairing',w'*v0);
assert(norm(w'*Al,inf)<1e-9 && norm(w'*Bl,inf)<1e-9);
end
