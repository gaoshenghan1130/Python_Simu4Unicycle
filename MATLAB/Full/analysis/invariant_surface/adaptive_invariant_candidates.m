function [values,names,residual] = adaptive_invariant_candidates(X,d,lambda,beta,dx)
% Normalized state functions and their actual full-model time derivatives.
% Adaptive lambda=lambda+(1-lambda)*sin(theta)^4.
p=d.p;c=p.JPz+p.JR+p.JW2;kappa=p.JW1*d.V/c;
th=X(:,7);s=X(:,3);r=X(:,9);sn=sin(th);cs=cos(th);
D=(c+p.mr*r.^2).*cs-p.R*p.mr*r.*sn;
H=s.*D/c+kappa*sn;
C=p.R*p.mr/c*r.*s.*sn;
lam=lambda+(1-lambda)*sn.^4;
values=[H H+C H+lambda*C H+lam.*C H+lambda*C+kappa*beta*sn.^3];
names={'Baseline nonlinear','Rod form','Constant mix','Adaptive mix','Constant mix + beta sin^3'};
residual=[];
if nargin<5,return;end
Ht=s.*(-(c+p.mr*r.^2).*sn-p.R*p.mr*r.*cs)/c+kappa*cs;
Hs=D/c;Hr=s.*(2*p.mr*r.*cs-p.R*p.mr*sn)/c;
Ct=p.R*p.mr/c*r.*s.*cs;Cs=p.R*p.mr/c*r.*sn;Cr=p.R*p.mr/c*s.*sn;
Hdot=Ht.*dx(:,7)+Hs.*dx(:,3)+Hr.*dx(:,9);
Cdot=Ct.*dx(:,7)+Cs.*dx(:,3)+Cr.*dx(:,9);
lamdot=4*(1-lambda)*sn.^3.*cs.*dx(:,7);
mixdot=Hdot+lambda*Cdot;
residual=[Hdot Hdot+Cdot mixdot Hdot+lam.*Cdot+lamdot.*C ...
    mixdot+3*kappa*beta*sn.^2.*cs.*dx(:,7)];
end
