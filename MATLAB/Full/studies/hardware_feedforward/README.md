# Hardware feedforward comparison

Run these MATLAB files from the Editor or add this folder to the MATLAB path:

```matlab
plot_controller_comparison
compare_experiment_simulation  % script: results appear in study
```

The first plots the three hardware trials. The second compares each trial with
full-model simulations initialized at launch, +0.1 s and +0.2 s. Both open
interactive figures and do not export PNG/PDF files by default.

- `data/`: the three original CSV logs and a snapshot of the embedded model/design parameters.
- `results/simulation_comparison/`: saved runs, measured initial conditions and prediction errors.
- `results/controller_comparison/`: archived earlier exports; these predate the final rod/yaw display sign changes. Run the MATLAB script for current plots.
- `legacy/`: the earlier Python plotting alternative, with its paths updated.

To update the saved numerical results:

```matlab
study = run_hardware_feedforward_comparison(struct('saveData',true));
```

The full nonlinear model is resolved relative to this directory, at `../../model`.
These scripts/data no longer depend on the firmware repository location.
Current/no-reset theta, rod position and yaw rate are inverted for display only.
Simulation initial conditions use native logged signs. Initial-condition CSV
values also use native signs. All runs use CS=3; the fixed trial uses both fixed
references, as confirmed by the user. Historical gains and CBF/damping settings
are reconstructed; motor torque per command remains an uncalibrated assumption.
Simulation runs independently of the experimental validity window. RMSE windows end at the simulated limit or the measured validity limit, so their
durations differ. Do not rank errors without checking `prediction_s`.

`compare_experiment_simulation.m` is an Editor Run entry script. For programmatic configuration use `study = run_hardware_feedforward_comparison(options)`.

For meeting plots, edit `simulationTotalTime` (seconds from launch) at the top of `compare_experiment_simulation.m`. It sets the common simulation endpoint and all plot x-axis limits. IC offsets must be smaller than this value. Curves can end earlier at model/measured validity limits.
