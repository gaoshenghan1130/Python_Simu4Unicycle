function test_variable_speed_invariant_forms()
root=fileparts(fileparts(mfilename('fullpath')));addpath(root,fullfile(root,'analysis','invariant_surface'));
evalc('seed=run_study(''feedforward_comparison'',struct(''duration'',.001,''show_figures'',false,''save_figures'',false,''save_data'',false));');
d=seed.design;p=d.p;c=p.JPz+p.JR+p.JW2;hc=c-p.JW1-(p.JPy+p.JPz-p.JPx);
w=[.746066041172;-.177218777588;.431152736416];X=zeros(2,12);
t=[.4;-.3];r=[.08;-.04];s=[.3;-.2];V=d.V+[.2;-.1];
X(:,7)=t;X(:,9)=r;X(:,3)=s;X(:,2)=V+s.*tan(t);
dx=zeros(size(X));dx(:,7)=[.2;-.1];dx(:,9)=[.1;-.2];
D=c+p.mr*r.^2-p.R*p.mr*r.*tan(t);
Q=p.R*p.mr*r.*(1+1./cos(t).^2)+(hc+p.mr*r.^2).*tan(t);
for k=1:2
    Vdot=(k-1)*[3;-4];
    dx(:,3)=(p.R*p.mr*r.*Vdot-p.JW1*V.*dx(:,7)-2*p.mr*r.*s.*dx(:,9)+s.*Q.*dx(:,7))./D;
    dx(:,2)=Vdot+dx(:,3).*tan(t)+s./cos(t).^2.*dx(:,7);
    [v,R]=variable_speed_invariant_forms(X,d,w,dx);
    if k==1,R0=R;else,assert(max(abs(R-R0),[],'all')<1e-10,'Vdot coefficient did not cancel.');end
    h=1e-6;vp=variable_speed_invariant_forms(X+h*dx,d,w);vm=variable_speed_invariant_forms(X-h*dx,d,w);
    assert(max(abs((vp-vm)/(2*h)-R),[],'all')<1e-7,'Full gradient mismatch.');
end
X(:,2)=d.V+s.*tan(t);v=variable_speed_invariant_forms(X,d,w);a=rearranged_invariant_forms(X,d);
assert(max(abs(v(:,1:3)-a),[],'all')<1e-12,'Nominal-speed slice mismatch.');
fprintf('PASS: variable-speed chain rule, reduced Vdot cancellation in all four forms, nominal-speed limit.\n');
end
