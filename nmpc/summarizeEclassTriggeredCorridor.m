function [summary, traces] = summarizeEclassTriggeredCorridor(outputRoot, fixedRoot, wheelRoot)
%SUMMARIZEECLASSTRIGGEREDCORRIDOR Compare triggered and continuously active constraints.
arguments
    outputRoot (1,1) string = fullfile(fileparts(mfilename('fullpath')), 'results', 'carsim_p2_triggered')
    fixedRoot (1,1) string = fullfile(fileparts(mfilename('fullpath')), 'results', 'carsim_p2')
    wheelRoot (1,1) string = fullfile(fileparts(mfilename('fullpath')), 'results', 'carsim_p1_refined')
end

cases = ["strong_split_reversed", "strong_split", "uniform_low_020"];
wheelRoots = [wheelRoot, fixedRoot, wheelRoot];
p = eclass7DoFParameters();
rows = cell(numel(cases),1);
traces = cell(size(rows));
for c = 1:numel(cases)
    reference = load(fullfile(wheelRoots(c),cases(c),'NMPC_wheel','eclassCarSimResult.mat'),'result');
    fixed = load(fullfile(fixedRoot,cases(c),'NMPC_wheel_corridor','eclassCarSimResult.mat'),'result');
    source = load(fullfile(outputRoot,cases(c),'NMPC_wheel_corridor_triggered','eclassCarSimResult.mat'),'result');
    W = reference.result;
    F = fixed.result;
    R = source.result;
    verifyMatched(W,F,R);
    [row, detail] = eclassCarSimDiagnostics(R,p);
    [trace, prefix] = verifyTrigger(R);
    detail.trigger = trace;
    if any(trace.Active)
        detail.corridor = eclassCorridorDiagnostics(R,trace.Active);
        maxSlack = max(detail.corridor.SelectedSlack_m);
    else
        maxSlack = 0;
    end
    row.WheelStopDistance_m = W.summary.ComparableDistance_m;
    row.WheelDistanceAtExit_m = W.summary.DistanceAtExit_m;
    row.FixedStopDistance_m = F.summary.ComparableDistance_m;
    row.FixedMinClearance_m = F.road.halfWidth-max(eclassCorridorEdge(F.run.x,p));
    row.Trigger_m = R.options.corridorTrigger;
    row.ActivationTime_s = R.run.CorridorActivationTime_s;
    row.ActiveSolves = nnz(trace.Active);
    row.MaxSelectedSlack_m = maxSlack;
    prefix = prefix(prefix<=numel(W.run.t));
    row.ComparedWheelSamples = numel(prefix);
    row.MaxWheelPrefixBrakeDifference_Nm = NaN;
    row.MaxWheelPrefixRearDifference_deg = NaN;
    if ~isempty(prefix)
        difference = W.run.requested(:,prefix)-R.run.requested(:,prefix);
        row.MaxWheelPrefixBrakeDifference_Nm = max(abs(difference(2:5,:)),[],'all');
        row.MaxWheelPrefixRearDifference_deg = rad2deg(max(abs(difference(1,:))));
    end
    rows{c} = row;
    traces{c} = detail;
end
summary = vertcat(rows{:});
save(fullfile(outputRoot,'eclassTriggeredCorridorSummary.mat'),'summary','traces');
disp(summary(:,{'Case','WheelStopDistance_m','WheelDistanceAtExit_m','FixedStopDistance_m', ...
    'StopDistance_m','DistanceAtExit_m','MinBodyClearance_m','ActivationTime_s','ActiveSolves', ...
    'MaxSelectedSlack_m','MaxWheelPrefixBrakeDifference_Nm'}));
end

function [trace, prefix] = verifyTrigger(R)
run = R.run;
trace = run.corridorTrigger;
assert(isequal(trace.Sample,[run.diagnostics.sample].') && height(trace)==height(run.solver), ...
    'Trigger decisions must align with control solves.');
trace.SolveTime_s = run.t(trace.Sample).';
first = find(~isfinite(trace.ProposalClearance_m) | trace.ProposalClearance_m<=R.options.corridorTrigger,1);
if isempty(first)
    assert(~any(trace.Active) && isnan(run.CorridorActivationTime_s), 'Unexpected constraint activation.');
    prefix = 1:numel(run.t);
else
    assert(~any(trace.Active(1:first-1)) && all(trace.Active(first:end)) && ...
        all(isnan(trace.ProposalClearance_m(first+1:end))) && ...
        run.CorridorActivationTime_s==trace.SolveTime_s(first), 'Constraint activation must latch at the first trigger.');
    prefix = 1:trace.Sample(first)-1;
end
end

function verifyMatched(W,F,R)
experimental = {'corridorReserve','corridorSlackWeight','corridorTrigger','solver'};
for reference = [W,F]
    assert(isequal(R.road,reference.road) && R.run.mode==reference.run.mode && ...
        norm(R.run.signals(:,1)-reference.run.signals(:,1),inf)<1e-6 && ...
        abs(R.summary.FrontCommand_deg-reference.summary.FrontCommand_deg)<1e-8, 'Unmatched CarSim initial conditions.');
    original = rmfield(reference.options,intersect(fieldnames(reference.options),experimental));
    current = rmfield(R.options,intersect(fieldnames(R.options),experimental));
    names = properties(reference.options.solver);
    sameSolver = isequal(names,properties(R.options.solver)) && all(cellfun(@(name) ...
        isequaln(reference.options.solver.(name),R.options.solver.(name)),names));
    assert(isequaln(original,current) && sameSolver, 'Unmatched controller options.');
end
assert(R.options.corridorReserve==F.options.corridorReserve && ...
    R.options.corridorSlackWeight==F.options.corridorSlackWeight, 'Unmatched corridor options.');
end
