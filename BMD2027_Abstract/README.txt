BMD 2027 — selected five-gain controller WITH feedforward

Main source: abstract.tex
Current layout preview: abstract.pdf (bibliography incomplete until references.bib is supplied)
Overleaf package: BMD2027_Overleaf.zip
Compiler: XeLaTeX; main file abstract.tex.
The prototype/model wrapfigure, explicit model coefficients, pseudo-velocity
terminology and compact result description are preserved. Title, authors,
affiliations and bibliography declarations follow the user's current source.
This is an expanded working draft.

Bibliography status:
  The current source cites cao2024autonomous, vizi2025steering and
  vizi2027modeling through references.bib. That file is missing locally.
  The preview therefore has unresolved citations and no bibliography.
  Preserve/use the existing references.bib when uploading into Overleaf,
  or add it to this folder before compiling locally. The ZIP does not
  contain fabricated or substitute bibliography entries.

New parameter table:
  Table 1 includes all 14 model parameters plus nominal speed and wheel
  angular speed, with descriptions and SI units. Values were checked
  against both model_parameters.m and the selected simulation metadata.
  Machine-readable values: data/model_parameters.json.

Current-state feedforward:
  Equation eq:ff explicitly uses theta(t) and sigma3(t), continuously
  compensating gravity and turning coupling in the linearized sigma_r
  equation. The actual controller already used current states; the
  numerical results and selected five gains have not changed.


SELECTED controller, physical gain convention:
  F = mr*(g*theta + R*omega*sigma3)
      - ell1*sigma1 - ell2*sigmar - ell3*(r-re)
      - ell4*(theta-theta_e) - ell5*(sigma3-sigma3_e).
  [ell1 ell2 ell3 ell4 ell5] =
    [-87.56270469549301, 153.8329346662456, 1485.1426434814944,
     -1424.0820336913762, -200.7911471472721].
  All five gains are PHYSICAL gains. Do not multiply ell4 by eta.
  The target is fixed: theta_e=0, C0=kappa*theta(0)+sigma3(0),
    sigma3_e=C0, re=beta*C0. Only Fff uses current theta and sigma3.
  Design variables were optimized jointly on the nonlinear model using
    differential evolution followed by Nelder-Mead, with the common state,
    terminal-error, control-force and peak-force objective used in the study.
  No force clipping or rod-travel limit is applied.

Manuscript figure:
  figures/lateral_state_projections.pdf/png contains ONLY the selected
  five-gain/feedforward nonlinear run at initial lean 4 deg, nominal speed
  1.2 m/s, zero passive damping, and zero other initial perturbations.
  The green reference is the intersection of the LINEAR design equilibrium
  and initial invariant planes. It is not a nonlinear invariant manifold.
  Force, no-feedforward, four-gain and recovery-boundary comparisons remain
  research artifacts outside the manuscript.

Authoritative saved result:
  data/five_gain_feedforward_final.mat, variable result:
    result.design.gains: physical five gains in feedback order
      [sigma1, sigmar, r-re, theta-theta_e, sigma3-sigma3_e].
    result.design.Keq: gains minus feedforward row, in model state order
      [sigma1, sigmar, r, theta, sigma3].
    result.runs{1}: t, X (12 nonlinear states), U=[F,M], metrics.
    result.xe: linear target in model state order.
  data/five_gain_feedforward_metrics.json: selected gains and outcome.
  data/geometry.json: controller-law, spectrum and geometry checks.
  Older data/results.mat and fixed_target_tuned.mat remain locally as
  historical four-gain/moving-reference metadata, not the current figure.

Rebuild the figure from selected saved data (no simulation rerun):
  python3 BMD2027_Abstract/matlab/export_abstract_figures.py
  Requires numpy, scipy, matplotlib; delivered figure uses this exporter.
  MATLAB alternative:
    addpath('BMD2027_Abstract/matlab'); export_abstract_figures();

Primary MATLAB nonlinear reproduction:
  addpath('BMD2027_Abstract/matlab');
  result=run_final_simulation();       % selected five gains WITH Fff, 4 deg
  % Optional: result=run_final_simulation(6);
  Requires the repository's MATLAB/Full/model folder. Uses saved gains,
  writes five_gain_feedforward_final.mat and rebuilds the manuscript figure.
  An alternate initial lean overwrites that result and figure; update the
  manuscript's initial-condition text accordingly if using an alternate run.
  MATLAB startup in this environment encountered a Qt/NEON error, so the
  updated native scripts have not been executed here. Delivered nonlinear
  data come from the independently checked Python model and DOP853 solver.

Verification of delivered selected data:
  Full-model Python translation matches the repository MATLAB linearization;
  generated C derivatives were independently checked to ~3.56e-15.
  The selected 4-deg run completes 60 s with DOP853 rtol=1e-10,
  atol=1e-12, max step 0.005 s. Optimization cost was checked at half step.
  Peak lean 13.47286 deg; peak mass travel 16.73406 cm;
  peak force 96.48930 N; final lean 0.00772413 deg.
  Exporters verify the full five-gain force law against saved U and verify
  four stable dynamic modes plus the linear invariant zero mode.

LaTeX (inside BMD2027_Abstract):
  mkdir -p /tmp/bmd-build
  latexmk -xelatex -interaction=nonstopmode -halt-on-error -outdir=/tmp/bmd-build abstract.tex
  cp /tmp/bmd-build/abstract.pdf abstract.pdf
