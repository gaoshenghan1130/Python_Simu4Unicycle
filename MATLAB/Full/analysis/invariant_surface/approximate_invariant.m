function a = approximate_invariant(X,d,dx)
%APPROXIMATE_INVARIANT Candidate Eq.12.10, NOT an exact nonlinear invariant.
% H=sigma3*((c+mr*r^2)*cos(theta)-R*mr*r*sin(theta))+JW1*V*sin(theta).
p=d.p;c=p.JPz+p.JR+p.JW2;
th=X(:,7);s=X(:,3);r=X(:,9);
D=(c+p.mr*r.^2).*cos(th)-p.R*p.mr*r.*sin(th);
a.H=s.*D+p.JW1*d.V*sin(th);
a.normalized=a.H/c;
a.linear=s+d.kappa*th;
% Eq.12.9 uses the gamma=0, phi_dot=V reduction. Its RHS is generally nonzero.
chat_minus_c=-p.JW1-(p.JPy+p.JPz-p.JPx);
rdot=X(:,4)+p.R*X(:,1);
a.reduced_Hdot=s.*((p.R*p.mr*r./cos(th)+chat_minus_c*sin(th)).*X(:,1) ...
    -p.R*p.mr*sin(th).*rdot);
if nargin>=3
 Htheta=s.*(-(c+p.mr*r.^2).*sin(th)-p.R*p.mr*r.*cos(th))+p.JW1*d.V*cos(th);
 Hr=s.*(2*p.mr*r.*cos(th)-p.R*p.mr*sin(th));
 a.full_Hdot=Htheta.*dx(:,7)+D.*dx(:,3)+Hr.*dx(:,9);
 a.reduction_mismatch=(a.full_Hdot-a.reduced_Hdot)/c;
end
end
