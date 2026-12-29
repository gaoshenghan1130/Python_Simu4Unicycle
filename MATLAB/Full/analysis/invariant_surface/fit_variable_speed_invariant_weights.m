function fit = fit_variable_speed_invariant_weights(cases,duration)
% Constant weights with sum=1; equal case weights, time-weighted RMS drift.
% Fits only the specified forward window, never the controller or trajectories.
AA=[];yy=[];theta=zeros(numel(cases),1);
for k=1:numel(cases)
    item=cases{k};q=item.runs.forward;idx=q.t<=duration;t=q.t(idx);
    assert(numel(t)>=2,'Weight-fitting window needs at least two samples.');
    value=variable_speed_invariant_forms(q.X(idx,:),item.design);
    initial=variable_speed_invariant_forms(item.initial_state',item.design);
    e=value(:,1:3)-initial(:,1:3);
    assert(all(isfinite(e),'all'),'Candidate singularity in fitting window.');
    dt=diff(t);wt=[dt(1);dt(1:end-1)+dt(2:end);dt(end)]/2/(t(end)-t(1));
    AA=[AA;[e(:,2)-e(:,1),e(:,3)-e(:,1)].*sqrt(wt)]; %#ok<AGROW>
    yy=[yy;-e(:,1).*sqrt(wt)]; %#ok<AGROW>
    theta(k)=item.spec(1);
end
assert(rank(AA)==2,'Three-form weights are not identifiable on these trajectories.');
u=AA\yy;w=[1-sum(u);u];
fit=struct('weights',w,'training_theta_deg',theta,'duration',duration, ...
    'objective','equal-case time-weighted RMS level drift','condition_number',cond(AA), ...
    'joint_rms_drift',norm(AA*u-yy)/sqrt(numel(cases)));
end
