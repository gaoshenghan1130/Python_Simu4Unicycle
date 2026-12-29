# Feedforward comparison after independent gain reoptimization

No-feedforward four- and five-gain controllers were independently optimized with the same objective, effective parameter bounds, population size (48), generation limit (30), local refinement budget (700), tuning horizon (20 s), and original 4-degree initial lean used for the feedforward designs. No force clipping, torque clipping, passive damping or rod-travel stops were applied. Each selected design was validated for 60 s with DOP853 at rtol=1e-10, atol=1e-12 and max step 0.005 s, with its objective rechecked at half the RK4 optimization step. These are best-found designs, not proofs of global optimality.

At initial lean 4 deg, optimized five-gain costs are nearly identical with and without feedforward (2.881799 and 2.884157). The optimized four-gain no-feedforward cost is lower than the selected four-gain feedforward cost (2.950553 versus 3.313351). This cost contains steady-state error terms as well as transient and force terms.

## Initial-lean sweep

The gains for each of the four selected controllers were held unchanged across 4,5,6,7,8,10,12,16,20 deg. For each initial state, C0, re and sigma3e were recomputed from the same equilibrium/invariant intersection. The 4-degree cases replayed the independently validated trajectories with maximum state errors below 1.64e-12. Each larger-angle run integrated up to 60 s or until the 85-degree lean/body-pitch guard. Recovery in the map means completion of 60 s, last-two-second lean within 1 deg, and lean rate below 0.01 rad/s.

All four selected controllers recover at 4 and 5 deg. Only the selected five-gain feedforward controller recovers at tested 6,7,8 deg. All four trigger a tilt guard at tested 10,12,16,20 deg. This is a finite initial-condition sweep of gains optimized at 4 deg, not a continuous region-of-attraction characterization, nor a proof that no-feedforward controllers could not recover larger angles after a different or multi-condition optimization.

Recommended representative angles: 5 deg for a stronger case where all four recover; 6 deg for a clearly separated stress case; 8 deg for a more aggressive stress case. The recovered five-gain feedforward response at 8 deg requires peak lean 36.79 deg, rod travel 56.04 cm and peak force 192.98 N, in this unrestricted simulation.

## Reproduction

Run matlab/fair_optimization/build_model.py; optimize_nofeedforward.py; export_nofeedforward_comparison.py; test_initial_lean.py; export_aggressive_lean.py. Feedforward designs are retained in fair_four_five_metrics.json; new no-feedforward designs are in nofeedforward_four_five_metrics.json. No manuscript files were changed by this experiment.

## four with_ff

Gains: [-180.73220586364778, 283.5326517009044, 1342.1690855123163, -731.0470084986829, 0.0]
Cost: 3.313351021087802
{'end': 60.0, 'peak_lean_deg': 13.758942411857582, 'peak_mass_cm': 17.390414094030067, 'peak_force_N': 98.76669048986074, 'final_lean_deg': -0.2957625955585762}

## four without_ff

Gains: [-128.12547250033577, 205.94567438927967, 1167.4297595038322, -624.6420202653346, 0.0]
Cost: 2.950553328840165
{'end': 60.0, 'peak_lean_deg': 13.764697441841774, 'peak_mass_cm': 17.27995546416513, 'peak_force_N': 83.75405448031034, 'final_lean_deg': -0.09702651739106367}

## five with_ff

Gains: [-87.56270469549301, 153.8329346662456, 1485.1426434814944, -1424.0820336913762, -200.7911471472721]
Cost: 2.8817991297792305
{'end': 60.0, 'peak_lean_deg': 13.472863392281004, 'peak_mass_cm': 16.734057415257396, 'peak_force_N': 96.4892990780729, 'final_lean_deg': 0.007724129270875166}

## five without_ff

Gains: [-115.78999515328654, 193.44876973867352, 1402.3946099746636, -1014.8070671621659, -83.06606410298066]
Cost: 2.884156826205138
{'end': 60.0, 'peak_lean_deg': 13.456954644958484, 'peak_mass_cm': 16.74805332293253, 'peak_force_N': 96.0808828034867, 'final_lean_deg': 0.012274744871019271}
