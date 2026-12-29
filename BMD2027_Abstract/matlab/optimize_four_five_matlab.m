function result=optimize_four_five_matlab(options)
% Native MATLAB nonlinear optimization: differential evolution + fminsearch.
% Run: addpath('BMD2027_Abstract/matlab'); result=optimize_four_five_matlab();
% No Global Optimization / Optimization Toolbox is required.
% Full defaults are expensive: each objective call integrates the full model.
% For a smoke run only:
% result=optimize_four_five_matlab(struct('population',8,'generations',1,'localEvaluations',20));
if nargin<1,options=struct();end
cfg=struct('population',48,'generations',30,'localEvaluations',700, ...
 'seed',104,'tuneDuration',20,'validateDuration',60);
keys=fieldnames(options);for k=1:numel(keys),assert(isfield(cfg,keys{k}),'Unknown option.');cfg.(keys{k})=options.(keys{k});end
validateattributes(cfg.population,{'numeric'},{'scalar','integer','>=',5});
validateattributes(cfg.generations,{'numeric'},{'scalar','integer','nonnegative'});
validateattributes(cfg.localEvaluations,{'numeric'},{'scalar','integer','positive'});
assert(cfg.tuneDuration>=5 && cfg.validateDuration>=cfg.tuneDuration);
folder=fileparts(fileparts(mfilename('fullpath')));repo=fileparts(folder);
addpath(fullfile(repo,'MATLAB','Full','model'));
s=load(fullfile(folder,'data','results.mat'),'result');r=s.result;d=r.design;p=d.p;
s=load(fullfile(folder,'data','fixed_target_tuned.mat'),'ell');ell=reshape(s.ell,1,4);
x0=r.initial_state;xe=r.xe;idx=d.idx;
scales=[80 150 850 415 80];
base=[ell(1:3) d.eta*ell(4) 0]./scales;
lower=[-3 -3 -3 -3 -4];upper=-lower;
% Param 4 is the effective lean gain on the initial linear invariant leaf.
% Physical ell4 = param4*415 + kappa*ell5, so all five gains remain free.
[par4,J4,log4]=search(4,base(1:4),cfg.seed);
[par5,J5,log5]=search(5,[par4 0],cfg.seed+1);
if J5>J4,par5=[par4 0];J5=J4;end
result=struct('settings',cfg,'objective','Shared normalized integral, tail error and peak-force cost', ...
 'four',validate(par4,J4),'five',validate(par5,J5),'historyFour',log4,'historyFive',log5);
save(fullfile(folder,'data','fair_four_five_matlab.mat'),'result');
disp(result.four.metrics);disp(result.five.metrics);

 function g=physical(par)
  if numel(par)==4,par=[par 0];end
  g=par.*scales;g(4)=g(4)+d.kappa*g(5);
 end
 function u=control(x,g)
  F=d.f*x(idx)-g(1)*x(1)-g(2)*x(4)-g(3)*(x(9)-xe(3)) ...
    -g(4)*(x(7)-xe(4))-g(5)*(x(3)-xe(5));
  lon=[x(2)-x(3)*tan(x(7))-d.V;x(5)-x(3)*tan(x(7));x(10)];
  u=[F;p.BP*d.V-d.Kl*lon];
 end
 function [value,terminal,direction]=guard(~,x)
  value=[deg2rad(85)-abs(x(7));deg2rad(85)-abs(x(10))];terminal=[1;1];direction=[-1;-1];
 end
 function [t,X,U]=simulate(par,duration,strict)
  g=physical(par);
  if strict,rtol=1e-10;atol=1e-12;step=.005;else,rtol=2e-7;atol=1e-9;step=.02;end
  opts=odeset('RelTol',rtol,'AbsTol',atol,'MaxStep',step,'Events',@guard);
  [t,X]=ode15s(@(t,x)model_rhs(t,x,control(x,g),p),(0:step:duration)',x0,opts);
  U=zeros(numel(t),2);for j=1:numel(t),U(j,:)=control(X(j,:)',g)';end
 end
 function J=cost(par)
  n=numel(par);outside=max(lower(1:n)-par,0)+max(par-upper(1:n),0);
  if any(outside),J=1e7+1e5*sum(outside.^2);return;end
  g=physical(par);K=[g(1) g(2) g(3) g(4) g(5)]-d.f;
  poles=eig(d.T'*(d.Alat-d.Blat*K)*d.T);
  if max(real(poles))>=-.05 || max(abs(poles))>300
   J=1e7+1e4*max(0,max(real(poles)));return;
  end
  try
   [t,X,U]=simulate(par,cfg.tuneDuration,false);
   if t(end)<cfg.tuneDuration-1e-7 || any(~isfinite(X(:)))
    J=1e8+1e5*(cfg.tuneDuration-t(end));return;
   end
   rd=p.R*X(:,1)+X(:,4);
   integrand=(X(:,7)/deg2rad(10)).^2+((X(:,9)-xe(3))/.1).^2 ...
     +.05*(X(:,1)/.5).^2+.05*(rd/.1).^2+.1*(U(:,1)/60).^2;
   tail=t>=cfg.tuneDuration-5;
   terminal=(X(tail,7)/deg2rad(1)).^2+((X(tail,9)-xe(3))/.01).^2 ...
     +((X(tail,3)-xe(5))/.1).^2;
   J=trapz(t,integrand)+2*trapz(t(tail),terminal)/5+.1*(max(abs(U(:,1)))/60)^2;
   if ~isfinite(J),J=1e9;end
  catch err
   if strcmp(err.identifier,'MATLAB:OperationTerminated'),rethrow(err);end
   J=1e9;
  end
 end
 function [best,Jbest,history]=search(n,center,seed)
  rng(seed);N=cfg.population;pop=zeros(N,n);values=zeros(N,1);
  pop(1,:)=center;values(1)=cost(center);
  assert(values(1)<1e6,'Initial design did not complete the nonlinear tuning run.');
  for i=2:N
   accepted=false;
   for attempt=1:100
    trial=center+randn(1,n)*.15;
    if n==5,trial(5)=rand*1.7-1.4;end
    trial=min(max(trial,lower(1:n)),upper(1:n));v=cost(trial);
    if v<1e6,pop(i,:)=trial;values(i)=v;accepted=true;break;end
   end
   if ~accepted,pop(i,:)=center;values(i)=values(1);end
  end
  history=zeros(cfg.generations,1);
  for generation=1:cfg.generations
   F=.35+rand*.5;
   for i=1:N
    pool=setdiff(1:N,i);abc=pool(randperm(N-1,3));
    [~,bestIndex]=min(values);
    donor=pop(bestIndex,:)+F*(pop(abc(1),:)-pop(abc(2),:));
    donor=min(max(donor,lower(1:n)),upper(1:n));
    mask=rand(1,n)<.8;mask(randi(n))=true;trial=pop(i,:);trial(mask)=donor(mask);
    v=cost(trial);if v<values(i),pop(i,:)=trial;values(i)=v;end
   end
   history(generation)=min(values);
   fprintf('%d gains: generation %d, J=%.8g\n',n,generation,history(generation));
  end
  [Jbest,j]=min(values);best=pop(j,:);
  opts=optimset('Display','off','MaxFunEvals',cfg.localEvaluations, ...
     'MaxIter',cfg.localEvaluations,'TolX',1e-5,'TolFun',1e-7);
  [local,Jlocal]=fminsearch(@cost,best,opts);
  if Jlocal<Jbest,best=local;Jbest=Jlocal;end
 end
 function z=validate(par,J)
  [t,X,U]=simulate(par,cfg.validateDuration,true);
  assert(t(end)>=cfg.validateDuration-1e-7,'Final validation triggered the tilt guard.');
  metrics=struct('peak_lean_deg',max(abs(rad2deg(X(:,7)))), ...
   'peak_mass_cm',100*max(abs(X(:,9))),'peak_force_N',max(abs(U(:,1))), ...
   'final_lean_deg',rad2deg(X(end,7)));
  z=struct('parameters',par,'gains',physical(par),'cost',J,'t',t,'X',X,'U',U,'metrics',metrics);
 end
end
