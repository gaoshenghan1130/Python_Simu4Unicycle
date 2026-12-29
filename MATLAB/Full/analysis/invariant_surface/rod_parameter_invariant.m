function [value,residual,reduced_residual] = rod_parameter_invariant(X,d,dx)
% Angle integrating factor with r held as a PARAMETER in angular quadrature.
% No trajectory history or fitted coefficients. Upright chart only.
% I=mu*sigma3+J; mu_theta=-p*mu, J_theta=mu*q.
if nargin<3,dx=[];end
p=d.p;c=p.JPz+p.JR+p.JW2;
hatc=c-p.JW1-(p.JPy+p.JPz-p.JPx);
th=X(:,7);r=X(:,9);s=X(:,3);N=numel(th);
value=nan(N,1);residual=nan(N,1);reduced_residual=nan(N,1);
D0=c+p.mr*r.^2;Dend=D0-p.R*p.mr*r.*tan(th);
% D is monotone in angle for fixed r. Reject paths crossing its singularity.
valid=find(abs(th)<pi/2 & Dend>1e-10*D0);
for first=1:256:numel(valid)
    ix=valid(first:min(first+255,numel(valid)));t=th(ix);rr=r(ix);ss=s(ix);n=numel(ix);
    z0=[ones(n,1);zeros(3*n,1)];
    [~,z]=ode45(@rhs,[0 1],z0,odeset('RelTol',2e-10,'AbsTol',2e-12,'MaxStep',.025));
    z=reshape(z(end,:),n,4);mu=z(:,1);J=z(:,2);mur=z(:,3);Jr=z(:,4);
    value(ix)=mu.*ss+J;
    if ~isempty(dx)
        [pp,qq,~,~,DD]=coeff(t,rr);
        I_theta=mu.*(qq-pp.*ss);I_r=mur.*ss+Jr;
        residual(ix)=mu.*dx(ix,3)+I_theta.*dx(ix,7)+I_r.*dx(ix,9);
        reduced_residual(ix)=(I_r-2*p.mr*rr.*ss.*mu./DD).*dx(ix,9);
    end
end
    function dz=rhs(u,z)
        z=reshape(z,n,4);[pp,qq,pr,qr]=coeff(u*t,rr);
        dz=[-pp.*z(:,1),z(:,1).*qq, ...
            -pr.*z(:,1)-pp.*z(:,3),z(:,3).*qq+z(:,1).*qr];
        dz=dz.*t;dz=dz(:);
    end
    function [pp,qq,pr,qr,DD]=coeff(a,rr)
        DD=c+p.mr*rr.^2-p.R*p.mr*rr.*tan(a);
        Dr=2*p.mr*rr-p.R*p.mr*tan(a);
        Q=p.R*p.mr*rr.*(1+1./cos(a).^2)+(hatc+p.mr*rr.^2).*tan(a);
        Qr=p.R*p.mr*(1+1./cos(a).^2)+2*p.mr*rr.*tan(a);
        pp=Q./DD;qq=p.JW1*d.V./DD;
        pr=(Qr.*DD-Q.*Dr)./DD.^2;qr=-p.JW1*d.V*Dr./DD.^2;
    end
end
