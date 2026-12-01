function summary = summarizeEclassValidation(outputRoot)
%SUMMARIZEECLASSVALIDATION Collect matched results and plot control metrics.
% Run the validation cases first. The original results are also supported
% when their directory is passed explicitly.
arguments
    outputRoot (1,1) string = fullfile(fileparts(mfilename('fullpath')), 'results', 'validation_low_speed')
end

cases = ["speed_50", "nominal_60", "speed_70", "swap_sides", "strong_split", "uniform_high"];
modes = ["ABS", "ABS+DYC", "NMPC"];
[~, defaults] = eclassSplitMuScenario();
p = eclass7DoFParameters();
rows = cell(size(cases));
labels = strings(size(cases));
referenceHandover = NaN;
for i = 1:numel(cases)
    file = fullfile(outputRoot, cases(i), 'eclassSplitMuResults.mat');
    if cases(i) == "nominal_60" && ~isfile(file)
        file = fullfile(fileparts(mfilename('fullpath')), 'results', 'eclassSplitMuResults.mat');
    end
    data = load(file, 'result');
    result = data.result;
    opt = result.options;
    assert(opt.sampleTime == defaults.sampleTime && opt.plantSubsteps == defaults.plantSubsteps && ...
        opt.predictionSubsteps == defaults.predictionSubsteps && isequal(opt.blockLengths, defaults.blockLengths), ...
        'Control or integration timing differs for %s.', cases(i));
    handover = p.absMinSpeed;
    if isfield(opt, 'lowSpeedHandover'), handover = opt.lowSpeedHandover; end
    if i == 1, referenceHandover = handover; end
    assert(handover == referenceHandover, 'Low-speed handover configuration differs for %s.', cases(i));
    assert(isequal(result.summary.Mode(:), modes.'), 'Control modes differ for %s.', cases(i));
    road = result.road;
    labels(i) = sprintf('%.0f | %.2f/%.2f', opt.initialSpeed*3.6, road.muLeft, road.muRight);

    resultRows = result.summary;
    resultRows.ComparableStop = false(height(resultRows), 1);
    resultRows.ComparableDistance_m = nan(height(resultRows), 1);
    resultRows.FirstExitTime_s = nan(height(resultRows), 1);
    resultRows.DistanceAtExit_m = nan(height(resultRows), 1);
    resultRows.PeakSlipAbsActive = zeros(height(resultRows), 1);
    resultRows.SpeedAtPeakSlip_kmh = zeros(height(resultRows), 1);
    resultRows.TimeSlipAbove040_s = zeros(height(resultRows), 1);
    for j = 1:height(resultRows)
        run = result.runs(j);
        dt = diff(run.t);
        delta = diff(run.x(11:15, :), 1, 2);
        assert(all(isfinite(run.x), 'all') && all(dt > 0), 'Invalid trajectory for %s.', cases(i));
        assert(all(abs(run.x(11,:)) <= p.rearMax+1e-8) && ...
            all(run.x(12:15,:) >= -1e-8 & run.x(12:15,:) <= p.brakeMax+1e-8, 'all') && ...
            all(abs(delta(1,:)) <= p.rearRate*dt+1e-8) && ...
            all(delta(2:5,:) >= -p.brakeRateDown*dt-1e-7 & ...
                delta(2:5,:) <= p.brakeRateUp*dt+1e-7, 'all'), 'Actuator limit violated for %s.', cases(i));
        stop = eclassStopOutcome(run, road, opt, p);
        resultRows.ComparableStop(j) = stop.comparable;
        resultRows.ComparableDistance_m(j) = stop.distance;
        resultRows.FirstExitTime_s(j) = stop.timeAtExit;
        resultRows.DistanceAtExit_m(j) = stop.distanceAtExit;
        rear = run.x(11, [2:numel(run.t), numel(run.t)]);
        steer = [result.frontSteer + zeros(2, numel(run.t)); rear; rear];
        wheelU = cos(steer).*(run.x(1,:)-p.yWheel.*run.x(3,:)) + ...
            sin(steer).*(run.x(2,:)+p.xWheel.*run.x(3,:));
        active = wheelU > p.absMinSpeed;
        slip = run.lambda;
        slip(~active) = -Inf;
        [resultRows.PeakSlipAbsActive(j), peakIndex] = max(slip(:));
        [~, peakTimeIndex] = ind2sub(size(slip), peakIndex);
        resultRows.SpeedAtPeakSlip_kmh(j) = hypot(run.x(1,peakTimeIndex),run.x(2,peakTimeIndex))*3.6;
        exceeds = any(active(:, 1:end-1) & run.lambda(:, 1:end-1) > 0.40, 1);
        resultRows.TimeSlipAbove040_s(j) = sum(dt .* exceeds);
    end
    n = height(resultRows);
    metadata = table(repmat(cases(i), n, 1), repmat(opt.initialSpeed*3.6, n, 1), ...
        repmat(road.muLeft,n,1), repmat(road.muRight,n,1), 'VariableNames', ...
        {'Case','InitialSpeed_kmh','MuLeft','MuRight'});
    rows{i} = [metadata, resultRows];
end
summary = vertcat(rows{:});
save(fullfile(outputRoot, 'eclassValidationSummary.mat'), 'summary');
disp(summary(:, {'Case','Mode','ComparableStop','ComparableDistance_m','DistanceAtExit_m', ...
    'CorridorOver_m','PeakSlipAbsActive','TimeSlipAbove040_s'}));
drawComparison(summary, labels, modes, outputRoot);
end

function drawComparison(summary, labels, modes, outputRoot)
fig = figure('Visible','off','Color','white','Position',[80 80 1110 720], 'PaperPositionMode','auto');
cleanup = onCleanup(@() close(fig));
layout = tiledlayout(fig,2,2,'TileSpacing','compact','Padding','loose');
title(layout,'E-Class braking on a 150 m left-hand curve');
properties = {'ComparableDistance_m','MaxAbsEy_m','CorridorOver_m','PeakSlipAbsActive'};
ylabels = {'Comparable distance to 1 km/h (m)','Peak |lateral error| (m)', ...
    'Peak body excursion beyond lane (m)','Peak wheel slip while ABS is active'};
colors = [0.38 0.44 0.56; 0.10 0.43 0.68; 0.81 0.31 0.12];
for i = 1:numel(properties)
    ax = nexttile(layout);
    values = reshape(summary.(properties{i}), numel(modes), []).';
    bars = bar(ax,values,'grouped');
    for j = 1:numel(modes)
        bars(j).FaceColor = colors(j,:);
        bars(j).EdgeColor = 'none';
        bars(j).DisplayName = modes(j);
    end
    if i == 1
        hold(ax,'on');
        limit = ylim(ax);
        invalidHeight = limit(1) + 0.025*diff(limit);
        for j = 1:numel(modes)
            invalid = isnan(values(:,j));
            if any(invalid)
                plot(ax,bars(j).XEndPoints(invalid),repmat(invalidHeight,1,nnz(invalid)), ...
                    'x','Color',colors(j,:),'LineWidth',1.6,'MarkerSize',6,'HandleVisibility','off');
            end
        end
        title(ax,'X indicates an invalid stop','FontWeight','normal');
    end
    if i == 4
        yline(ax,0.40,'--','Guard threshold','Color',[0.32 0.32 0.32]);
    end
    xticks(ax,1:numel(labels));
    xticklabels(ax,labels);
    xtickangle(ax,18);
    ylabel(ax,ylabels{i});
    if i >= 3
        xlabel(ax,'Initial speed (km/h) | left/right road friction');
    end
    grid(ax,'on');
    ax.GridAlpha = 0.15;
    ax.FontSize = 9;
    if i == 1
        legend(ax,'Location','northwest','Box','off');
    end
end
print(fig,fullfile(outputRoot,'eclassValidationComparison.png'),'-dpng','-r160');
end
