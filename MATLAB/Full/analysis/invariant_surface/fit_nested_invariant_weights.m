function [three,four] = fit_nested_invariant_weights(cases,duration)
% Nested least squares: the original basis is unchanged; kV=0 recovers it.
AA=[];yy=[];
for k=1:numel(cases)
    item=cases{k};q=item.runs.forward;idx=q.t<=duration;t=q.t(idx);
    v=rearranged_invariant_forms(q.X(idx,:),item.design);v0=rearranged_invariant_forms(item.initial_state',item.design);e=v-v0;
    C=velocity_correction_term(q.X(idx,:),item.design)-velocity_correction_term(item.initial_state',item.design);
    assert(all(isfinite([e C]),'all'));
    dt=diff(t);wt=[dt(1);dt(1:end-1)+dt(2:end);dt(end)]/2/(t(end)-t(1));
    AA=[AA;[e(:,2)-e(:,1),e(:,3)-e(:,1),C].*sqrt(wt)]; %#ok<AGROW>
    yy=[yy;-e(:,1).*sqrt(wt)]; %#ok<AGROW>
end
assert(rank(AA)==3,'Basis is not identifiable on the selected training data.');
u3=AA(:,1:2)\yy;u4=AA\yy;
sse3=norm(AA(:,1:2)*u3-yy)^2;sse4=norm(AA*u4-yy)^2;
assert(sse4<=sse3+1e-12*max(1,sse3),'Nested least-squares objective increased.');
three=struct('weights',[1-sum(u3);u3],'velocity_gain',0,'duration',duration, ...
    'joint_rms_drift',sqrt(sse3/numel(cases)),'condition_number',cond(AA(:,1:2)));
four=struct('weights',[1-sum(u4(1:2));u4(1:2)],'velocity_gain',u4(3),'duration',duration, ...
    'joint_rms_drift',sqrt(sse4/numel(cases)),'condition_number',cond(AA));
end
