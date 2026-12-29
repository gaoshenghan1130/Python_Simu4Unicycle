# Reoptimized fixed-target four- and five-gain comparison

Both controllers use the same current-state feedforward, fixed target, longitudinal regulator, full nonlinear plant, speed 1.2 m/s, initial lean 4 deg, zero passive damping, and no actuator clipping or travel limits. There is no hard 60 N force constraint.

The objective is a 20 s integral of normalized lean, displacement error, lean rate, mass velocity, and control-force costs, plus a final-5-second state-error cost and a peak-force penalty. The exact scales and weights are saved in fair_four_five_metrics.json.

All four physical gains are free in the four-gain search. All five are free in the five-gain search. The fifth parameter is represented as invariant-drift feedback to avoid linear redundancy; the saved gains are converted back to the physical controller formula. The five-gain population includes the newly optimized four-gain solution with ell5=0.

Both searches use differential evolution with the same population size (48), generation limit (30), local-refinement budget (700 evaluations), and bounds for the shared effective linear gains. Results are the best found for this objective and initial condition, not proofs of global optimality.

The generated C model was checked against the Python translation at 30 random states (maximum derivative error 3.56e-15). The baseline RK4 response was checked against the saved nonlinear trajectory. The selected designs were independently integrated with SciPy DOP853 for 60 s (rtol 1e-10, atol 1e-12, maximum step 0.005 s); the cost was also recomputed at half the optimization step. Both settle to constant near-upright states.

## Four gains

Physical gains: [-180.73220586364778, 283.5326517009044, 1342.1690855123163, -731.0470084986829, 0.0]
Cost: 3.313351021
Metrics: {'end': 60.0, 'peak_lean_deg': 13.758942411857582, 'peak_mass_cm': 17.390414094030067, 'peak_force_N': 98.76669048986074, 'final_lean_deg': -0.2957625955585762}

## Five gains

Physical gains: [-87.56270469549301, 153.8329346662456, 1485.1426434814944, -1424.0820336913762, -200.7911471472721]
Cost: 2.881799130
Metrics: {'end': 60.0, 'peak_lean_deg': 13.472863392281004, 'peak_mass_cm': 16.734057415257396, 'peak_force_N': 96.4892990780729, 'final_lean_deg': 0.007724129270875166}

## Reproduction

Run matlab/fair_optimization/build_model.py, then optimize.py, then export_plots.py. Requires clang, sympy, numpy, scipy, and matplotlib. The selected results are saved as data/fair_four_five_trials.mat. The manuscript and its current default controller are unchanged by this experiment.
