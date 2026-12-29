## Active comparison: independently overshoot-tuned LQR

The current presentation uses `tune_pure_lqr.m` and `tune_full_lqr.m`, holding the original equilibrium controllers unchanged. LQR diagonal cost-weight ratios are searched and locally refined to minimize peak absolute lean, with feasibility penalties. Search uses 12s trajectories; selected gains are validated at20s with tighter tolerances. These are best-found search results, not proven global optima.

`run_overshoot_comparison.m` scans recovery with these fixed gains; data are in `Overshoot_Tuned/`. `export_overshoot_slides.m` exports the updated scan. The comparison is at0.5deg initial lean for reduced model and1.5deg for full model. See `tuned_lqr_summary.json` and `tuned_full_lqr_summary.json` for gains and metrics. The original equilibrium gains are not matched to the new LQR gains.

The following documents the earlier local-gain-matched diagnostic, which is superseded in the current presentation.

# Pure LQR comparison

Run `run_comparison.m` in MATLAB to reproduce simulations and CSV/MAT/JSON results. Run `export_slides.m` to export the presentation figures from saved data. Neither changes production controller defaults.

Both methods share the nonlinear plant within each comparison, initial state, horizon (20 s), lateral force cap (27.5 N) and rod travel (±0.075 m). Full-model runs also share speed1.2 m/s, rod damping6.5 Ns/m, longitudinal regulator and torque cap15 Nm. A run stops at the first stroke crossing or45° lean/body tilt; no end-stop impact model is used.

Reduced model: new LQR designed using Bryson-normalized Q = diag(1/(5°)^2,1,1/.075²,1/.5²), R=1/27.5² in state order [theta,thetadot,r,rdot]. The equilibrium-controller gains are mapped so that its force Jacobian at upright exactly equals the LQR gain. This tests nonlinear geometry with identical local feedback; it does not reuse the older independently tuned reduced gains. The script asserts the gain identity.

Full model: pure LQR means fixed relative-equilibrium operating-point input plus linear feedback on four controllable coordinates; the target is selected to be compatible with the initial linear invariant. No current-state force feedforward or state-dependent rod reference is included. The geometric controller uses the existing archived equilibrium-reference design. Numerical weights and coordinates differ between design formulations; this compares complete designs, not only nonlinear terms. Both permit steady turning. The baseline is not a full-state heading/path tracker.

Recovery requires completion at20 s and, during the final2 s, |lean|<0.1°, |lean rate|<0.01rad/s and |physical rod speed|<0.005m/s. Zero turning is not required. The scan varies only positive initial lean; rod offset and other perturbations are zero. It is a one-dimensional sampled recovery slice, not a certified or multidimensional ROA.

Largest successful tested lean and first failed point:
- Reduced pure LQR:0.59° /0.60°; equilibrium:0.58° /0.59°.
- Full pure LQR:1.625° /1.65°; equilibrium:1.60° /1.625°.

At reduced initial lean0.5°, peaks (LQR/equilibrium): lean3.89596/3.92333°, rod6.25611/6.31188cm. At full initial lean1.5°, peaks: lean6.73605/5.94585°, rod6.89393/6.90606cm, force7.99145/13.59812N. Thus this study shows a full-model transient tradeoff, not a recovery-range enlargement.
