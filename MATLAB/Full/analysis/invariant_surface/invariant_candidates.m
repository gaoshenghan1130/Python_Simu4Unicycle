function [values,names,alpha,residual] = invariant_candidates(X,d,lambdas,dx)
% State functions with the SAME first-order scale sigma3+kappa*theta.
% Not exact invariants of the full plant. Valid in the |theta|<pi/2 chart.
if nargin<3,lambdas=[0 1];end
p=d.p;c=p.JPz+p.JR+p.JW2;
delta=-p.JW1-(p.JPy+p.JPz-p.JPx);alpha=(c+delta)/c;
th=X(:,7);s=X(:,3);r=X(:,9);
assert(all(abs(th)<pi/2),'Candidates use the upright coordinate chart.');
mu=cos(th).^alpha;
extent=max(abs(th));J=zeros(size(th));
if extent>0
    % Dense quadrature as a FUNCTION OF ANGLE, not a trajectory integral.
    quad=ode45(@(u,z)cos(u).^alpha,[0 extent],0, ...
        odeset('RelTol',1e-12,'AbsTol',1e-14,'MaxStep',.01));
    J=sign(th).*reshape(deval(quad,abs(th)),size(th));
    % Independently check representative quadrature values.
    for u=[extent/2 extent]
        exact=integral(@(v)cos(v).^alpha,0,u,'RelTol',1e-12,'AbsTol',1e-13);
        assert(abs(deval(quad,u)-exact)<1e-8*max(1,abs(exact)),'Angle quadrature mismatch.');
    end
end
linear=s+d.kappa*th;
H=(s.*((c+p.mr*r.^2).*cos(th)-p.R*p.mr*r.*sin(th))+p.JW1*d.V*sin(th))/c;
correction=p.R*p.mr*r.*s.*sin(th)/c;
if nargin<4
    theta_form=rod_parameter_invariant(X,d);theta_dot=[];
else
    [theta_form,theta_dot]=rod_parameter_invariant(X,d,dx);
end
rod_form=H+correction;
I_mu=s.*mu+d.kappa*J;
I_mu_rod=(1+p.mr*r.^2/c).*s.*mu+d.kappa*J;
I_cubic=linear+p.mr/c*r.^2.*s-alpha/2*th.^2.*s-d.kappa*alpha/6*th.^3;
values=[linear H theta_form rod_form I_mu I_mu_rod I_cubic ...
    H+lambdas(1)*correction H+lambdas(2)*correction];
names={'Linear','Baseline nonlinear','Theta form','Rod form','Integrating factor', ...
    'Integrating factor + rod','Cubic approximation','Mix: tuned RMS','Mix: tuned peak'};
residual=[];
if nargin<4,return;end
[~,~,base]=adaptive_invariant_candidates(X,d,0,0,dx);
Hd=base(:,1);Cd=base(:,2)-Hd;
mud=-alpha*tan(th).*mu;
mu_dot=(s.*mud+d.kappa*mu).*dx(:,7)+mu.*dx(:,3);
P=1+p.mr*r.^2/c;
mu_rod_dot=(P.*s.*mud+d.kappa*mu).*dx(:,7)+P.*mu.*dx(:,3) ...
    +2*p.mr/c*r.*s.*mu.*dx(:,9);
cubic_dot=(d.kappa-alpha*th.*s-d.kappa*alpha/2*th.^2).*dx(:,7) ...
    +(1+p.mr*r.^2/c-alpha/2*th.^2).*dx(:,3)+2*p.mr/c*r.*s.*dx(:,9);
residual=[dx(:,3)+d.kappa*dx(:,7),Hd,theta_dot,Hd+Cd,mu_dot,mu_rod_dot, ...
    cubic_dot,Hd+lambdas(1)*Cd,Hd+lambdas(2)*Cd];
end
