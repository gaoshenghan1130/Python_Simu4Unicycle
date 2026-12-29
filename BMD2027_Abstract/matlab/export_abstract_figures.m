function geometry=export_abstract_figures(result)
% Export the feedback-revised abstract figures from saved, unmodified runs.
% Model and saved data use [sigma1 sigmar r theta sigma3].
folder=fileparts(fileparts(mfilename('fullpath')));
if nargin<1
 s=load(fullfile(folder,'data','five_gain_feedforward_final.mat'),'result');result=s.result;
end
d=result.design;q=result.runs{1};idx=[1 2 4 3 5];
A=d.Alat(idx,idx);B=d.Blat(idx);K=d.Keq(idx);
w=d.w(idx);C=result.C0;alpha=d.a;beta=d.b;kappa=d.kappa;
Ac=A-B*K;poles=eig(Ac);
assert(sum(real(poles)<-1e-8)==4 && min(abs(poles))<1e-8);
[~,~,Vzero]=svd(Ac);v0=Vzero(:,end);v0=v0/(w'*v0);tangent=[0;0;1;alpha-beta*kappa;-kappa];
assert(norm(w'*A,inf)<1e-9 && norm(w'*B,inf)<1e-9);
assert(norm(Ac*v0,inf)<1e-8 && abs(w'*v0-1)<1e-10);
assert(abs(w'*tangent)<1e-10);
f=d.f(idx);assert(norm((A+B*f)*tangent,inf)<1e-8);
assert(norm(A*[0;0;0;beta*C;C]+B*result.Fe,inf)<1e-8);
assert(abs(A(2,3)+d.p.g)<1e-9 && abs(A(2,4))<1e-9, ...
 'The actual rod pseudovelocity equation contains -g*theta, not -g*r.');
x0=result.initial_state(d.idx);x0=x0(idx);
Xoriginal=q.X(:,d.idx);
expected=Xoriginal*d.f'-(Xoriginal-result.xe')*d.gains';
assert(norm(expected-q.U(:,1),inf)<1e-8,'Five-gain controller/data mismatch.');
X=Xoriginal(:,idx);
geometry=struct('controller','Five-gain fixed target with feedforward','state_order','sigma1,sigmar,theta,r,sigma3', ...
 'alpha',alpha,'beta',beta,'kappa',kappa,'C0',C,'ell',d.gains, ...
 'closed_loop_poles',eig(Ac),'zero_eigenvector',v0, ...
 'w_dot_zero_eigenvector',w'*v0,'intersection_tangent',tangent, ...
 'nonlinear_final_C',X(end,:)*w,'linear_target',result.xe(idx), ...
 'nonlinear_terminal_state',X(end,:)');
figdir=fullfile(folder,'figures');
f=figure('Visible','off','Color','w','Position',[80 80 1150 470]);
tl=tiledlayout(f,1,2,'TileSpacing','compact','Padding','compact');
cols=[.09 .40 .65;.09 .40 .65;.05 .45 .23];
ths=linspace(min(X(:,3))-.025,max(X(:,3))+.025,300);
for j=1:2
 ax=nexttile(tl);hold(ax,'on');
 if j==1,col=4;scale=100;ref=(alpha-beta*kappa)*ths+beta*C;yl='$r$ (cm)';
 else,col=5;scale=1;ref=C-kappa*ths;yl='$\sigma_3$ (rad/s)';end
 hi=plot(ax,rad2deg(ths),scale*ref,'-.','Color',cols(3,:),'LineWidth',1.6);
 hn=plot(ax,rad2deg(X(:,3)),scale*X(:,col),'-','Color',cols(1,:),'LineWidth',1.8);
 plot(ax,rad2deg(x0(3)),scale*x0(col),'ko','MarkerFaceColor','k','MarkerSize',6,'HandleVisibility','off');
 plot(ax,rad2deg(X(end,3)),scale*X(end,col),'s','Color',cols(1,:),'MarkerFaceColor','w','MarkerSize',7,'HandleVisibility','off');
 xlabel(ax,'$\theta$ (deg)','Interpreter','latex');ylabel(ax,yl,'Interpreter','latex');
 set(ax,'FontName','Times New Roman','FontSize',15,'Box','on');grid(ax,'on');
 if j==1,title(ax,'(a) Lean and mass displacement','FontWeight','normal');
 else,title(ax,'(b) Lean and yaw rate','FontWeight','normal');end
end
lg=legend([hn hi],{'Nonlinear trajectory','Equilibrium / invariant intersection'}, ...
 'Orientation','horizontal','Box','off','FontSize',12);lg.Layout.Tile='south';
exportgraphics(f,fullfile(figdir,'lateral_state_projections.pdf'),'ContentType','vector');
exportgraphics(f,fullfile(figdir,'lateral_state_projections.png'),'Resolution',180);close(f);
save(fullfile(folder,'data','geometry.mat'),'geometry');
disp(geometry);
end
