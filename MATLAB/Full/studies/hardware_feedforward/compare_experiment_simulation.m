%% Experiment vs simulation: click Run in the MATLAB Editor.
% Opens three interactive figures. Results remain in workspace variable study.
% No figures or numerical files are exported unless saveData is enabled below.

% Adjustable settings
simulationTotalTime = 1;  % seconds from launch: simulation end time AND plot x-axis
comparisonOptions = struct();
comparisonOptions.startOffsets = [0 0.1 0.2]; % seconds after launch
comparisonOptions.duration = simulationTotalTime;
comparisonOptions.totalDuration = simulationTotalTime;
comparisonOptions.showFigures = true;
comparisonOptions.simulationYawPlotSign = -1; % invert yaw changes about each measured IC (display only); +1 restores it
comparisonOptions.saveData = false;
comparisonOptions.cbfEnabled = false;
% Advanced options (gains, motor conversion, limits) are documented in
% run_hardware_feedforward_comparison.m and can be set here as well.
% comparisonOptions.motorNmPerCommand = 1;

% Resolve the calculation function and data relative to this script.
comparisonDir = fileparts(mfilename('fullpath'));
addpath(comparisonDir);
study = run_hardware_feedforward_comparison(comparisonOptions);
