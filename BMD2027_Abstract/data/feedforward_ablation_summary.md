# Feedforward ablation with unchanged gains

Both the reoptimized four-gain and five-gain fixed-target controllers were run with and without the ENTIRE term Fff=mr*(g*theta+R*omega*sigma3). Physical gains, fixed reference values, initial state, nominal speed, and longitudinal regulator were identical within each pair. There was no gain reoptimization, constant-force replacement, input clipping, or rod travel stop.

Four full 60-second nonlinear simulations used DOP853, rtol=1e-10, atol=1e-12, maximum step 0.005 s. FF-on runs replayed the preceding optimized trajectories to within 4.53e-13 maximum state error. All four runs completed and settled to constant states.

Observation: transient peak lean, displacement and force change little. The four-gain controller happens to have smaller final lean error with FF removed (-0.118 deg versus -0.296 deg); the five-gain controller has larger final lean error with FF removed (0.654 deg versus 0.0077 deg). This is an ablation of the existing designs, not a comparison after reoptimizing the no-FF controllers.

At the selected linear target, the feedback errors vanish but the required equilibrium force is nonzero. Turning off all of Fff therefore removes this balancing force and changes the closed-loop equilibrium; no reference correction was introduced in this ablation.

## four_with_ff

{'end_time': 60.0, 'completed': True, 'peak_lean_deg': 13.758942411857582, 'peak_mass_cm': 17.390414094030067, 'peak_force_N': 98.76669048986074, 'final_lean_deg': -0.2957625955585762, 'tail_lean_mean_deg': -0.29576259555837553, 'tail_lean_span_deg': 4.001798892261377e-13, 'final_mass_cm': 3.1581330607408935, 'final_sigma3': 0.2905769913222588, 'replay_max_state_error': 0.0}

## four_without_ff

{'end_time': 60.0, 'completed': True, 'peak_lean_deg': 13.634505963523738, 'peak_mass_cm': 17.06912102387287, 'peak_force_N': 97.19149593335081, 'final_lean_deg': -0.11777563045122447, 'tail_lean_mean_deg': -0.11777563045103188, 'tail_lean_span_deg': 3.859967900865513e-13, 'final_mass_cm': 3.2735314215977245, 'final_sigma3': 0.2782763612230555}

## five_with_ff

{'end_time': 60.0, 'completed': True, 'peak_lean_deg': 13.47286339228098, 'peak_mass_cm': 16.73405741525737, 'peak_force_N': 96.4892990780729, 'final_lean_deg': 0.007724129270872394, 'tail_lean_mean_deg': 0.007724129270830442, 'tail_lean_span_deg': 8.551666319522866e-14, 'final_mass_cm': 3.3538675966756153, 'final_sigma3': 0.26952241114594017, 'replay_max_state_error': 4.5297099404706387e-13}

## five_without_ff

{'end_time': 60.0, 'completed': True, 'peak_lean_deg': 13.25485984426438, 'peak_mass_cm': 16.214908155516817, 'peak_force_N': 94.91410452156298, 'final_lean_deg': 0.6540240305960127, 'tail_lean_mean_deg': 0.6540240305959802, 'tail_lean_span_deg': 7.904787935331115e-14, 'final_mass_cm': 3.7708601136256847, 'final_sigma3': 0.22474250541365468}

Reproduction: run matlab/fair_optimization/compare_feedforward.py. Full trajectories are in data/feedforward_ablation_trials.mat; summary and gains are in data/feedforward_ablation_metrics.json.
