function steps = eclassCorridorDiagnostics(R, active)
%ECLASSCORRIDORDIAGNOSTICS Verify the constrained plans saved by CarSim.
run = R.run;
if nargin < 2
    active = true(height(run.solver),1);
end
record = run.diagnostics(active);
detail = [record.corridor];
solver = run.solver(active,:);
reserve = R.options.corridorReserve;
clearance = cat(3,detail.clearance_m);
nodes = sum(R.options.blockLengths)*R.options.predictionSubsteps;
assert(size(clearance,1)==nodes && size(clearance,3)==height(solver) && ...
    all([detail.reserve_m]==reserve) && all(isfinite(clearance),'all'), 'Incomplete corridor trajectories.');
minimum = reshape(min(clearance,[],1),2,[]).';
slack = [[detail.selectedSlack_m].',[detail.fallbackSlack_m].'];
assert(all(slack>=0,'all') && all(reserve-minimum<=slack+1e-9,'all'), ...
    'A saved plan violates a predicted corridor constraint with its selected slack.');
selected = logical(solver.Accepted);
violation = [detail.solverViolation_m].';
repair = zeros(height(solver),1);
hasRepair = isfield(detail,'candidateRepair_m');
if hasRepair
    repair = [detail.candidateRepair_m].';
end
assert(all(violation(selected)-repair(selected)<=R.options.solver.ConstraintTolerance*R.options.scales.ey+1e-10), ...
    'The optimizer accepted a candidate outside its feasibility tolerance.');
steps = table(run.t([record.sample]).',minimum(:,1),minimum(:,2),slack(:,1),slack(:,2), ...
    [detail.solverSlack_m].',violation,selected,solver.ExitFlag, ...
    'VariableNames',{'SolveTime_s','PredictedMinClearance_m','FallbackMinClearance_m', ...
    'SelectedSlack_m','FallbackSlack_m','SolverSlack_m','SolverViolation_m','Accepted','ExitFlag'});
if hasRepair
    steps.CandidateRepair_m = repair;
    steps.SelectedPlan = [detail.selectedPlan].';
    steps.BestFallbackPlan = [detail.bestFallbackPlan].';
    assert(isequal(steps.SelectedPlan=="sqp",selected),'Saved plan and acceptance log disagree.');
end
end
