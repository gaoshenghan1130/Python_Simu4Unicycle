function test_nonlinear_sigma3_equation()
% Independent verification of the simplified constrained and exact full laws.
root=fileparts(fileparts(mfilename('fullpath')));addpath(root);
captured=evalc('seed=run_study(''feedforward_comparison'',struct(''duration'',.001,''show_figures'',false));'); %#ok<NASGU>
d=seed.design;p=d.p;c=p.JPz+p.JR+p.JW2;
for j=1:20
 x=d.xe;x(1)=.2*sin(j);x(3)=.5*cos(j);x(4)=.1*cos(2*j);
 x(7)=.3*sin(2*j);x(9)=.12*sin(3*j);
 t=tan(x(7));Ar=p.JPx+p.JR+p.JW2-p.JPy-p.JW1+p.mr*x(9)^2;
 simplified=(-p.JW1*d.V*x(1)-2*p.mr*x(9)*x(3)*x(4) ...
     +x(1)*x(3)*(p.R*p.mr*x(9)*t^2+Ar*t)) ...
     /(c+p.mr*x(9)^2-p.R*p.mr*x(9)*t);
 [~,~,~,existing]=balance_rod_reference_rate(x,d);
 assert(abs(simplified-existing)<1e-12);
 % Full expression is verified away from gamma=0, with arbitrary inputs.
 x(10)=.15*cos(j);x(5)=.1*sin(j);x(2)=d.V+.1*cos(j);
 u=[8*sin(j);.5*cos(j)];M=mass_matrix(x,p);b=model_residual(x,u,p);
 delta=M(2,2)*M(5,5)-M(2,5)^2;
 full=(-b(3)+M(1,3)*b(1)/M(1,1) ...
     +M(2,3)*(M(5,5)*b(2)-M(2,5)*b(5))/delta) ...
     /(M(3,3)-M(1,3)^2/M(1,1)-M(2,3)^2*M(5,5)/delta);
 dx=model_rhs(0,x,u,p);
 assert(abs(full-dx(3))<1e-11);
end
fprintf('PASS: reduced nonlinear sigma3 equation and exact full-plant elimination.\n');
end
