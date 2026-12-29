function measure_max_precise_dec09
base=fileparts(mfilename('fullpath'));out=fullfile(base,'Boundary_Dec09');a=load(fullfile(out,'candidate.mat'));s=a.s;p=s.d.p;xe=zeros(12,1);xe(2)=s.d.V;rows=[];brackets=[];
for ray=1:2
 for m=1:2
  if ray==1&&m==1,grid=[.5 4 6 8 9 10 12 15 20 30 40 60 80];elseif ray==1,grid=[.5 2 3 4 4.5 5 6 8 10 20 40 80];elseif m==1,grid=[.5 10 15 18 18.5 19 20 25 30 40 60 80];else,grid=[.5 15 25 30 35 40 45 50 60 70 80];end
  last=NaN;lo=NaN;hi=NaN;
  for th=grid
   met=run(th,ray,m,120);rows=[rows;ray m th met];fprintf('MAX ray%d m%d th%.4f stable%d t%.1f span%.4g rate%.4g\n',ray,m,th,met(1:4));save(fullfile(out,'max_precise_progress.mat'),'rows');
   if met(1),last=th;elseif isfinite(last),lo=last;hi=th;break;end
  end
  if isfinite(lo)
   for k=1:8
    th=(lo+hi)/2;met=run(th,ray,m,120);rows=[rows;ray m th met];fprintf('REF ray%d m%d th%.4f stable%d t%.1f span%.4g rate%.4g\n',ray,m,th,met(1:4));if met(1),lo=th;else,hi=th;end;save(fullfile(out,'max_precise_progress.mat'),'rows');if hi-lo<.05,break;end
   end
  end
  brackets=[brackets;ray m lo hi];writematrix(rows,fullfile(out,'max_precise_scan.csv'));writematrix(brackets,fullfile(out,'max_precise_brackets.csv'));
 end
end
save(fullfile(out,'max_precise_results.mat'),'rows','brackets','s');
 function met=run(th,ray,m,T)
  x0=xe;x0(7)=deg2rad(th);if ray==2,x0(9)=eigenline_reference(x0(7),0,s.d);end
  opts=odeset('RelTol',1e-10,'AbsTol',1e-12,'MaxStep',.01,'Events',@stop);if m==1,opts=odeset(opts,'Jacobian',@(t,x)jac(x,m));end
  try
   [t,X]=ode15s(@(t,x)model_rhs(t,x,ctrl(x,m),p),[0 T],x0,opts);tail=t>max(0,t(end)-10);span=max(rad2deg(X(tail,7)))-min(rad2deg(X(tail,7)));rate=max(abs(X(tail,1)));rd=max(abs(p.R*X(tail,1)+X(tail,4)));ok=t(end)>T-.01&&span<.1&&rate<.003&&rd<.003;met=[ok t(end) span rate rd rad2deg(X(end,7)) max(abs(rad2deg(X(:,7))))];
  catch err,met=[0 0 NaN NaN NaN NaN NaN];fprintf('ERROR %s: %s\n',err.identifier,err.message);end
 end
 function J=jac(x,m),J=zeros(12);for jj=1:12,z=x;z(jj)=z(jj)+1i*1e-20;J(:,jj)=imag(model_rhs(0,z,ctrl(z,m),p))/1e-20;end,end
 function u=ctrl(x,m),if m==1,F=-s.bestK*s.S*(x-xe);else,uu=balance_feedforward_control(x,s.d,'state',s.cfg);F=uu(1);end;u=[F;p.BP*s.d.V-s.Kl*[x(2)-s.d.V;x(5);x(10)]];end
 function [v,term,dir]=stop(~,x),v=[deg2rad(85)-abs(x(7));deg2rad(85)-abs(x(10))];term=[1;1];dir=[-1;-1];end
end
