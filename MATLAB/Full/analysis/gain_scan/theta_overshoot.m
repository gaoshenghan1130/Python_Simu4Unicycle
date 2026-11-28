function value = theta_overshoot(theta_deg)
%THETA_OVERSHOOT Absolute lean excursion beyond its initial magnitude, in deg.
% A larger steady lean is penalized, even if reached monotonically.
value=max(0,max(abs(theta_deg))-abs(theta_deg(1)));
end
