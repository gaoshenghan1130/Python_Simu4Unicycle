%% Controller comparison: run this script to open interactive MATLAB figures.
% No files are exported. Each axes has its own pan/zoom/reset toolbar.
% LAUNCH BEGIN is timestamped by the following telemetry packet (VELOCITY entry).
% No CBF annotation, smoothing, or additional angle zeroing is applied.

scriptDir = fileparts(mfilename('fullpath'));
logDir = fullfile(scriptDir, 'data');
files = {'fixedwithoutreset.csv', 'currentFFwithoutreset.csv', ...
         'currentFFwithreset.csv'};
labels = {'Fixed / no reset', 'Current FF / no reset', ...
          'Current FF / theta reset'};

% Settings
beforeLaunch = 2;                 % seconds
afterLaunch = 5;                  % seconds
launchIndex = 1;                  % which LAUNCH BEGIN event to use
wheelRadius = 0.25275;            % m; v = R * phi_dot
makeOverview = false;            % also open the 6-by-3 grouped figure
% Columns: theta, rod position, yaw rate. Only the second trial is inverted.
plotSigns = [1 1 1; -1 -1 -1; 1 1 1];

assert(beforeLaunch >= 0 && afterLaunch > 0, 'Invalid plotting window.');
colors = [40 100 165; 212 84 84; 20 135 124] / 255;
titles = {'Lean angle', 'Rod position', 'Pendulum angle', ...
          'Forward speed', 'Yaw rate', 'Wheel angular rate'};
ylabels = {'$\theta$ (deg)', '$r$ (mm)', '$\gamma$ (deg)', ...
           '$v$ (m/s)', '$\dot{\psi}$ (rad/s)', '$\dot{\phi}$ (rad/s)'};
trials = struct([]);
for k = 1:numel(files)
    [data, launch] = readControllerLog(fullfile(logDir, files{k}), launchIndex);
    time = data(:, 1) - launch;
    keep = time >= -beforeLaunch & time <= afterLaunch;
    assert(nnz(keep) >= 2, 'Requested window has fewer than two packets: %s', files{k});
    data = data(keep, :);
    gamma = rad2deg(data(:, 4));
    gamma([false; abs(diff(gamma)) > 180]) = NaN; % break wrapped angle jumps
    trials(k).time = time(keep);
    trials(k).launch = launch;
    trials(k).values = [plotSigns(k, 1)*rad2deg(data(:, 2)), ...
        plotSigns(k, 2)*1000*data(:, 10), gamma, wheelRadius*data(:, 7), ...
        plotSigns(k, 3)*data(:, 9), data(:, 7)];
    fprintf('%s: launch = %.3f s\n', labels{k}, launch);
end

fig = figure('Name', 'Controller comparison', 'NumberTitle', 'off', ...
    'Color', 'w', 'Position', [80 60 1100 880]);
layout = tiledlayout(fig, 3, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
title(layout, {'Controller comparison | launch aligned', ...
    'Current FF / no reset: theta, rod position and yaw rate inverted'}, ...
    'FontSize', 13, 'Interpreter', 'none');
for signal = 1:6
    ax = nexttile(layout);
    hold(ax, 'on');
    for k = 1:numel(trials)
        plot(ax, trials(k).time, trials(k).values(:, signal), ...
            'Color', colors(k, :), 'LineWidth', 1.4, 'DisplayName', labels{k});
    end
    configureAxes(ax, titles{signal}, ylabels{signal}, beforeLaunch, afterLaunch);
    if signal == 1
        legend(ax, 'Location', 'best', 'Interpreter', 'none', 'FontSize', 9);
    end
end

if makeOverview
    figOverview = figure('Name', 'Controller trials by case', 'NumberTitle', 'off', ...
        'Color', 'w', 'Position', [120 60 1250 950]);
    layoutOverview = tiledlayout(figOverview, 6, numel(trials), ...
        'TileSpacing', 'compact', 'Padding', 'compact');
    title(layoutOverview, 'Dashed line: LAUNCH BEGIN / VELOCITY entry');
    for signal = 1:6
        for k = 1:numel(trials)
            ax = nexttile(layoutOverview);
            plot(ax, trials(k).time, trials(k).values(:, signal), ...
                'Color', colors(k, :), 'LineWidth', 1.3);
            heading = titles{signal};
            if signal == 1
                heading = sprintf('%s | launch %.3f s', labels{k}, trials(k).launch);
            end
            configureAxes(ax, heading, ylabels{signal}, beforeLaunch, afterLaunch);
        end
    end
end

function configureAxes(ax, heading, ylabelText, before, after)
    hold(ax, 'on');
    xline(ax, 0, '--', 'Launch', 'Color', [0.15 0.2 0.3], ...
        'HandleVisibility', 'off', 'LabelVerticalAlignment', 'bottom');
    yline(ax, 0, '-', 'Color', [0.75 0.78 0.82], 'HandleVisibility', 'off');
    xlim(ax, [-before after]);
    title(ax, heading, 'Interpreter', 'none');
    ylabel(ax, ylabelText, 'Interpreter', 'latex');
    xlabel(ax, 'Time from launch (s)');
    grid(ax, 'on');
    ax.Color = [0.98 0.985 0.995];
    ax.FontSize = 10;
    ax.Box = 'off';
    % Axes are deliberately unlinked: pan/zoom each subplot independently.
    axtoolbar(ax, {'pan', 'zoomin', 'zoomout', 'restoreview'});
    ax.Interactions = [panInteraction zoomInteraction];
end

function [data, launch] = readControllerLog(path, launchIndex)
    % These logs can contain literal backslash-r/backslash-n suffixes.
    text = strrep(fileread(path), '\r\n', '');
    lines = regexp(text, '\r\n|\n|\r', 'split');
    data = zeros(numel(lines), 11);
    count = 0;
    pendingLaunch = false;
    launchTimes = [];
    for lineNumber = 1:numel(lines)
        line = strtrim(lines{lineNumber});
        if isempty(line) || startsWith(line, 'Timestamp')
            continue
        end
        command = regexp(line, '^---\s*CHIP CMD:\s*(.*?)\s*---$', 'tokens', 'once');
        if ~isempty(command)
            pendingLaunch = pendingLaunch || strcmp(strtrim(command{1}), 'LAUNCH BEGIN');
            continue
        end
        fields = strsplit(line, ',');
        assert(numel(fields) >= 11, 'Invalid telemetry: %s:%d', path, lineNumber);
        values = str2double(fields(1:11));
        assert(all(isfinite(values)), 'Nonfinite telemetry: %s:%d', path, lineNumber);
        if count > 0
            assert(values(1) > data(count, 1), ...
                'Clock reset/duplicate: %s:%d; split sessions first.', path, lineNumber);
        end
        count = count + 1;
        data(count, :) = values;
        if pendingLaunch
            launchTimes(end + 1) = values(1); %#ok<AGROW>
            pendingLaunch = false;
        end
    end
    assert(~pendingLaunch, 'Launch marker has no following packet: %s', path);
    assert(count >= 2, 'Fewer than two telemetry packets: %s', path);
    assert(launchIndex >= 1 && launchIndex == fix(launchIndex) && ...
        launchIndex <= numel(launchTimes), 'Requested launch event missing: %s', path);
    data = data(1:count, :);
    launch = launchTimes(launchIndex);
end
