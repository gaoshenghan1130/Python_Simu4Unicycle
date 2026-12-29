function refine_boundary_dec09
base=fileparts(mfilename('fullpath'));out=fullfile(base,'Boundary_Dec09');a=load(fullfile(out,'candidate.mat'));s=a.s;p=s.d.p;xe=zeros(12,1);xe(2)=s.d.V;results=[];runs=cell(11,2);angles=25:.5:30;
for k=1:numel(angles)
 x0=xe;x0(7)=deg2rad(angles(k));x0(9)=eigenline_reference(x0(7),0,s.d);
 for m=1:2
 [t,X]=ode15s(@(t,x)model_rhs(t,x,ctrl(x,m),p),[0 25],x0,odeset('RelTol',1e-9,'AbsTol',1e-11,'MaxStep',.01,'Events',@stop));tail=t>max(0,t(end)-3);res=[angles(k),m,t(end),max(abs(rad2deg(X(:,7)))),rad2deg(X(end,7)),max(abs(rad2deg(X(tail,7)))),max(abs(X(tail,1))),max(abs(p.R*X(tail,1)+X(tail,4)))];results=[results;res];runs{k,m}=struct('t',t,'X',X,'x0',x0,'metrics',res);fprintf('%g m%d t%.3f peak%.3f final%.6f tail%.6f rate%.4g\n',angles(k),m,res(3:7));
 end
end
writematrix(results,fullfile(out,'refined.csv'));save(fullfile(out,'refined.mat'),'runs','results','angles','s');
 function u=ctrl(x,m)
 if m==1,F=-s.bestK*s.S*(x-xe);else,uu=balance_feedforward_control(x,s.d,'state',s.cfg);F=uu(1);end;u=[F;p.BP*s.d.V-s.Kl*[x(2)-s.d.V;x(5);x(10)]];
 end
 function [v,term,dir]=stop(~,x),v=[deg2rad(85)-abs(x(7));deg2rad(85)-abs(x(10))];term=[1;1];dir=[-1;-1];end
end
