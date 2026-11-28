function d = full_turning_lqr_design(base,x0,mode)
%FULL_TURNING_LQR_DESIGN Full-model SVD LQR from the supplied Overleaf text.
% Prescribe theta_e=0 and select the compatible turning rate as in Overleaf.
% zero_force is an optional alternative experiment, not the default target.
if nargin<3,mode='upright';end
p=base.p; idx=[1:7 9 10];
values=arrayfun(@mismatch,linspace(-.8,.8,41));
grid=linspace(-.8,.8,41);
brackets=find(values(1:end-1).*values(2:end)<=0);
assert(~isempty(brackets),'No compatible target in the yaw search interval.');
roots=arrayfun(@(j)fzero(@mismatch,grid(j:j+1)),brackets);
[~,j]=min(abs(roots)); omega=roots(j);
[xe,ue,A,B,w,neutral_sv]=candidate(omega);
C=ctrb(A,B); [U,S]=svd(C);
[~,~,~,~,counts]=ctrbf(A,B,eye(9));
assert(sum(counts)==8,'Overleaf rank-eight assumption fails at this target.');
T=U(:,1:8);
assert(norm(T*T'-(eye(9)-w*w'),'fro')<1e-6, ...
    'Raw controllability SVD and neutral-subspace checks disagree.');
Q=diag([2 1 1 2 1 .5 20 20 5]); Ru=diag([.1 .1]);
Kc=lqr(T'*A*T,T'*B,T'*Q*T,Ru); K=Kc*T';
poles=eig(T'*(A-B*K)*T);
assert(max(real(poles))<-1e-6,'Full-model transverse LQR is unstable.');
rate=zeros(12,1);rate(6)=omega;rate(8)=base.V;
d=struct('xe',xe,'ue',ue,'A',A,'B',B,'idx',idx,'w',w,'T',T, ...
 'K',K,'Kc',Kc,'Q',Q,'Ru',Ru,'omega',omega,'rate',rate,'poles',poles, ...
 'target_mode',mode,'controllable_rank',sum(counts),'singular_values',diag(S), ...
 'neutral_singular_values',neutral_sv,'compatibility_residual',w'*(x0(idx)-xe(idx)));
assert(abs(d.compatibility_residual)<1e-8);
    function h=mismatch(om)
        [x,~,~,~,ww]=candidate(om);h=ww'*(x0(idx)-x(idx));
    end
    function [x,u,A,B,w,sv]=candidate(om)
        if strcmp(mode,'zero_force')
            theta=fzero(@(th)force(th,om),[-pi/3 pi/3]);
        elseif strcmp(mode,'upright')
            theta=0;
        else
            error('Unknown target mode: %s',mode);
        end
        [r,F]=eigenline_reference(theta,om,base);
        x=zeros(12,1);x(2)=base.V+om*sin(theta);x(3)=om*cos(theta);
        x(5)=om*sin(theta);x(6)=x0(6);x(7)=theta;x(9)=r;
        u=[F;p.BP*base.V];dx=model_rhs(0,x,u,p);
        assert(norm(dx([1:5 7 9 10]),inf)<1e-9,'Invalid turning equilibrium.');
        A=zeros(9);B=zeros(9,2);h=1e-20;
        for a=1:9
            z=x;z(idx(a))=z(idx(a))+1i*h;dx=model_rhs(0,z,u,p);A(:,a)=imag(dx(idx))/h;
        end
        for a=1:2
            z=u;z(a)=z(a)+1i*h;dx=model_rhs(0,x,z,p);B(:,a)=imag(dx(idx))/h;
        end
        % Cross-check the uncontrollable zero mode without powers of A.
        stack=[A';B']; stack=stack./max(vecnorm(stack,2,2),1);
        [~,Sn,Vn]=svd(stack,0);sv=diag(Sn);w=Vn(:,end);
        if w(7)<0,w=-w;end
        assert(sv(end)<1e-10*sv(1) && sv(end-1)>1e-8*sv(1), ...
            'Expected one uncontrollable zero mode; do not discard a controllable mode.');
        assert(max(norm(w'*A,inf),norm(w'*B,inf))<1e-8);
    end
    function F=force(th,om)
        [~,F]=eigenline_reference(th,om,base);
    end
end
