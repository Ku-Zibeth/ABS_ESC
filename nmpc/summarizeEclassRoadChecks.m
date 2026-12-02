function summary = summarizeEclassRoadChecks(outputRoot)
%SUMMARIZEECLASSROADCHECKS Compare surface direction, uniform grip and handover speed.
arguments
    outputRoot (1,1) string = fullfile(fileparts(mfilename('fullpath')), 'results', 'carsim_validation')
end

split = ["strong_split","strong_split_reversed"];
uniform = ["uniform_high","uniform_low","uniform_low_020"];
cases = [split,uniform];
p = eclass7DoFParameters();
rows = {};
for i = 1:numel(cases)
    directories = ["ABS","NMPC"];
    if ismember(cases(i),split)
        directories = ["ABS","NMPC_handover_3","NMPC"];
    end
    results = cell(size(directories));
    for j = 1:numel(directories)
        data = load(fullfile(outputRoot,cases(i),directories(j),'eclassCarSimResult.mat'),'result');
        R = data.result;
        results{j} = R;
        assert(norm(R.run.signals(:,1)-results{1}.run.signals(:,1),inf)<1e-6 && ...
            abs(R.summary.FrontCommand_deg-results{1}.summary.FrontCommand_deg)<1e-8, ...
            'Starting conditions differ in %s.',cases(i));
        stop = eclassStopOutcome(R.run,R.road,R.options,p);
        assert(isequaln(R.summary.ComparableDistance_m,stop.distance),'Unexpected stop-distance classification.');
        row = R.summary;
        row.MuLeft = R.road.muLeft;
        row.MuRight = R.road.muRight;
        row.HandoverSetting_kmh = NaN;
        if R.run.mode == "NMPC"
            row.HandoverSetting_kmh = R.options.lowSpeedHandover*3.6;
        end
        x = R.run.x;
        row.MinimumBodyClearance_m = R.road.halfWidth-max(eclassCorridorEdge(x,p));
        steer = deg2rad(R.run.signals(15:18,:));
        vxWheel = cos(steer).*(x(1,:)-p.yWheel.*x(3,:)) + ...
            sin(steer).*(x(2,:)+p.xWheel.*x(3,:));
        inside = true(size(R.run.t));
        if isfinite(stop.timeAtExit), inside = R.run.t <= stop.timeAtExit; end
        slip = -R.run.signals(19:22,:);
        slip(~(vxWheel>p.absMinSpeed & inside)) = -Inf;
        [row.PeakSlipInCorridor,peakIndex] = max(slip(:));
        [~,sample] = ind2sub(size(slip),peakIndex);
        row.PeakSlipSpeed_kmh = 3.6*hypot(x(1,sample),x(2,sample));
        above = any(slip(:,1:end-1)>0.40,1);
        row.TimeSlipAbove040InCorridor_s = sum(diff(R.run.t).*above);
        rows{end+1,1} = row; %#ok<AGROW>
    end
    if ismember(cases(i),split)
        A = results{2}.run;
        B = results{3}.run;
        n = find(B.t >= B.HandoverTime_s-1e-8,1);
        assert(~isempty(n) && numel(A.t)>=n && norm(A.x(:,1:n)-B.x(:,1:n),inf)<1e-5, ...
            'Handover runs differ before the 12 km/h transition in %s.',cases(i));
    end
end
summary = vertcat(rows{:});
save(fullfile(outputRoot,'eclassRoadSensitivitySummary.mat'),'summary');
disp(summary(:,{'Case','Mode','HandoverSetting_kmh','ComparableStop','ComparableDistance_m', ...
    'DistanceAtExit_m','MaxAbsEy_m','MinimumBodyClearance_m','PeakSlipInCorridor', ...
    'PeakSlipSpeed_kmh','TimeSlipAbove040InCorridor_s'}));
end
