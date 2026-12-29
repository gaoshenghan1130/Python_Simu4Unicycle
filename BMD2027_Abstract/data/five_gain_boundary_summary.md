# Five-gain feedforward comparison and initial-lean boundary

Only the two independently reoptimized five-gain controllers are displayed in five_gain_only_* and five_gain_theta*_states figures. Four-gain data are preserved but not included in these new plots.

At initial lean 4 deg, with/without feedforward costs are 2.881799 and 2.884157, with almost identical transients and force. At tested 6,7,8 deg, only the feedforward version recovers. This statement is limited to those tested angles: larger angles such as 10 deg fail for both.

Gains remain fixed at their 4-degree optimization. Targets re and sigma3e are recomputed for each initial state from the same linear equilibrium/invariant equations. All other perturbations start at zero. Passive damping, actuator clipping and rod travel stops are absent.

Recovery is defined by completion of the test horizon, absolute lean below 1 deg and lean rate below 0.01 rad/s over the final two seconds. A lean/body-pitch guard terminates the run at 85 deg. A coarse positive-angle scan and bisection locate the observed transition; this is not a proof of the global maximum recoverable state.

## With feedforward

60 s transition bracket: 8.00000000 to 8.00781250 deg.
Long verification: 8.00 deg recovered for 120 s; 8.01 deg hit the tilt guard at 8.2015 s. Both used DOP853 rtol=1e-10, atol=1e-12, max step 0.0025 s.

## Without feedforward

60 s transition bracket: 5.85937500 to 5.86718750 deg.
Long verification: 5.85 deg recovered for 120 s; 5.87 deg hit the tilt guard at 7.5875 s. Both used DOP853 rtol=1e-10, atol=1e-12, max step 0.0025 s.

At 8 deg, the unrestricted feedforward simulation requires approximately 56.04 cm peak mass displacement and 192.98 N peak force. The result must not be read as a hardware-constrained recovery limit.

Reproduction: matlab/fair_optimization/find_five_gain_boundary.py, followed by export_five_gain_only.py. Raw traces are in data/five_gain_recovery_boundary_trials.mat, and the metadata and brackets are in data/five_gain_recovery_boundary.json.
