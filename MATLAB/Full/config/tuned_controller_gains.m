function gains = tuned_controller_gains()
%TUNED_CONTROLLER_GAINS Validated gains from separate local scans.
% Full model: speed 1.2 m/s, B_p=0, B_r=6.5; theta0=1.5 deg,
% rod0=0, duration=validation_duration=20 s.
% Intersection scan: yaw_rate0=0.05 rad/s; gains retained unchanged.
% Current-state FF scan: only theta and phi_dot initially nonzero (yaw_rate0=0).
% 3025 points/controller, +/-30% around the previous tuned gains.
% Intersection uses the force row only; M2 retains independent longitudinal LQR.
% Full scan/replay evidence: results/controller_gain_scan_rod0/.
% Intersection candidate #1718: normal_gain=20, tangent_gain=1.
gains.curve=[ ...
 -1.126627201188884, 2.2838700053926297, 34.899170913899461, -7.735025827753268, ...
 -0.099558749223280049, -0.086801561036835964, -0.025873571105991641; ...
 0.001477043005651651, -0.0012634010964047695, -0.019947648231704133, 0.051161652374316767, ...
 -0.020446529602418238, -0.022298775702482877, -0.061476617642938762];
% Current-state force FF theta-only candidate #3024; fixed rod target.
% FF gain was tuned for linear-reference FF; retained for the nonlinear options.
% FF scan evidence: results/controller_gain_scan_theta_only_ff/.
gains.balance=[-19.056143117255864, 44.218991666780859, 664.66173868408646, -69.083084357440868];
gains.speed=1.2;
end
