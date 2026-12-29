function [C,Cdot,info] = velocity_correction_term(X,d,dx)
% Independent extra term; DOES NOT replace the original three basis functions.
% I4=a*I_sigma+b*I_theta+d*I_r+kV*C, with a+b+d=1.
if nargin<3,dx=[];end
p=d.p;c=p.JPz+p.JR+p.JW2;
t=X(:,7);r=X(:,9);s=X(:,3);V=X(:,2)-s.*tan(t);deltaV=V-d.V;
C=-p.R*p.mr/c*r.*cos(t).*deltaV;Cdot=[];
info=struct('V',V,'deltaV',deltaV);
if ~isempty(dx)
    Vdot=dx(:,2)-dx(:,3).*tan(t)-s./cos(t).^2.*dx(:,7);
    Cdot=-p.R*p.mr/c*((dx(:,9).*cos(t)-r.*sin(t).*dx(:,7)).*deltaV ...
        +r.*cos(t).*Vdot);
    info.Vdot=Vdot;
end
end
