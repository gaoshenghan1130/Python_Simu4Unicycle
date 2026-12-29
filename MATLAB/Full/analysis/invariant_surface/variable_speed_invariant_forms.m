function [value,residual,info] = variable_speed_invariant_forms(X,d,weights,dx)
% Three rearrangements with a variable-speed correction, plus fixed combination.
% V0=d.V is constant; Vactual=phi_dot is reconstructed from pseudovelocities.
% The candidate is FOUR dimensional: (theta,r,sigma3,Vactual).
if nargin<3||isempty(weights),weights=[.746066041172;-.177218777588;.431152736416];end
if nargin<4,dx=[];end
weights=weights(:);assert(numel(weights)==3&&abs(sum(weights)-1)<1e-9);
p=d.p;c=p.JPz+p.JR+p.JW2;
th=X(:,7);r=X(:,9);s=X(:,3);
V=X(:,2)-s.*tan(th);deltaV=V-d.V;
D=c+p.mr*r.^2-p.R*p.mr*r.*tan(th);
valid=abs(th)<pi/2 & abs(D)>1e-10*(c+p.mr*r.^2);
h=p.R*p.mr*r./D;h(~valid)=NaN;
Xt=X;Xt(:,3)=s-h.*deltaV;
info=struct('V',V,'deltaV',deltaV,'D',D,'shifted_sigma3',Xt(:,3),'valid',valid);
if isempty(dx)
    three=rearranged_invariant_forms(Xt,d);
    residual=[];
else
    Vdot=dx(:,2)-dx(:,3).*tan(th)-s./cos(th).^2.*dx(:,7);
    Dt=-p.R*p.mr*r./cos(th).^2;
    Dr=2*p.mr*r-p.R*p.mr*tan(th);
    ht=-p.R*p.mr*r.*Dt./D.^2;
    hr=p.R*p.mr*(D-r.*Dr)./D.^2;
    dXt=dx;dXt(:,3)=dx(:,3)-h.*Vdot ...
        -deltaV.*(ht.*dx(:,7)+hr.*dx(:,9));
    [three,R]=rearranged_invariant_forms(Xt,d,dXt);
    residual=[R R*weights];info.Vdot=Vdot;
end
value=[three three*weights];
end
