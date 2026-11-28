function sheet = eigenline_zero_force_surface(d,theta_limits_deg,sigma3_limits,r_limits)
%EIGENLINE_ZERO_FORCE_SURFACE Fe=0 without imposing equilibrium equation 6.4.
% Solve g*sin(theta)+R*V*sigma3+R*sigma3^2*tan(theta)-r*sigma3^2=0
% on a (sigma3,r) grid. This parameterization includes sigma3=theta=0
% for every r and avoids division by sigma3 at the origin.
assert(all(abs(theta_limits_deg)<90),'Use lean limits strictly inside +/-90 degrees.');
sigma=linspace(sigma3_limits(1),sigma3_limits(2),161);
if sigma3_limits(1)<=0 && sigma3_limits(2)>=0, sigma=unique([sigma 0]); end
[s3,r]=meshgrid(sigma,linspace(r_limits(1),r_limits(2),121));
lo=deg2rad(theta_limits_deg(1))*ones(size(s3));
hi=deg2rad(theta_limits_deg(2))*ones(size(s3));
valid=force(lo)<=0 & force(hi)>=0;
% The derivative g*cos(theta)+R*sigma3^2*sec(theta)^2 is positive
% throughout this lean domain, so each valid pair has exactly one root.
for iteration=1:48
    mid=(lo+hi)/2; positive=force(mid)>0;
    hi(positive)=mid(positive); lo(~positive)=mid(~positive);
end
theta=(lo+hi)/2; residual=force(theta); theta(~valid)=NaN;
assert(any(valid(:)),'No Fe=0 surface points inside this plotting domain.');
assert(max(abs(residual(valid)))<1e-9,'Fe=0 surface residual is too large.');
sheet=struct('theta',theta,'sigma3',s3,'r',r,'valid',valid, ...
    'force_residual',d.p.mr*residual);
    function value=force(th)
        value=d.p.g*sin(th)+d.p.R*d.V*s3+d.p.R*s3.^2.*tan(th)-r.*s3.^2;
    end
end
