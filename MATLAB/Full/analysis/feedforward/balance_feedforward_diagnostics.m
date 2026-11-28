function d = balance_feedforward_diagnostics(d,cfg)
%BALANCE_FEEDFORWARD_DIAGNOSTICS Reduced straight-rolling design linearization.
% These are not the full nonlinear closed-loop poles at a turning target.
d.K5=[d.ell(1:3) d.eta*d.ell(4) 0];
rod_map=zeros(1,5);
if strcmp(cfg.rod_reference,'state')
 rod_map=[0 0 0 d.GT/(d.p.g*d.p.mr) d.H*d.V/(d.p.g*d.p.mr)];
end
d.effective_K5=d.K5-d.ell(3)*rod_map;
if isfield(cfg,'track_rod_reference_rate')&&cfg.track_rod_reference_rate
 beta=d.p.R-d.GT/(d.p.g*d.p.mr)+d.kappa*d.H*d.V/(d.p.g*d.p.mr);
 d.effective_K5(1)=d.effective_K5(1)+d.ell(2)*beta;
end
d.fixed_matrix=d.T'*(d.Al-d.Bl*d.effective_K5)*d.T;
d.state_matrix=d.T'*(d.Al+d.Bl*d.f-d.Bl*d.effective_K5)*d.T;
d.fixed_poles=eig(d.fixed_matrix);d.state_poles=eig(d.state_matrix);
d.lean_gain_change=d.p.mr*(d.p.g-d.p.R*d.V*d.kappa);
d.pole_model='reduced straight-rolling design linearization';
end
