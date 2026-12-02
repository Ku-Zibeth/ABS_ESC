function summary = summarizeEclassCorridorExperiments(outputRoot, referenceRoot)
%SUMMARIZEECLASSCORRIDOREXPERIMENTS Compare completed CarSim corridor ablations.
arguments
    outputRoot (1,1) string = fullfile(fileparts(mfilename('fullpath')), 'results', 'carsim_mu_grid_v50_followup')
    referenceRoot (1,1) string = fullfile(fileparts(mfilename('fullpath')), 'results', 'carsim_mu_grid_v50')
end

referenceMode = "NMPC_wheel_corridor_triggered";
experiments = ["repair","repair_feedback","repair_feedback_handover","always_on"];
modeDirectories = [referenceMode+"_"+experiments(1:3),"NMPC_wheel_corridor"];
p = eclass7DoFParameters();
cases = dir(fullfile(outputRoot,'muL_*'));
rows = cell(numel(cases)*(numel(experiments)+1),1);
rowCount = 0;
for k = find([cases.isdir])
    caseId = string(cases(k).name);
    files = fullfile(outputRoot,caseId,modeDirectories,'eclassCarSimResult.mat');
    complete = find(isfile(files));
    if isempty(complete)
        continue
    end
    reference = load(fullfile(referenceRoot,caseId,referenceMode,'eclassCarSimResult.mat'),'result');
    B = reference.result;
    rowCount = rowCount+1;
    rows{rowCount} = summarizeRun(B,"baseline",p);
    for i = complete
        data = load(files(i),'result');
        R = data.result;
        verifyMatched(B,R,experiments(i));
        rowCount = rowCount+1;
        rows{rowCount} = summarizeRun(R,experiments(i),p);
    end
end
assert(rowCount>0,'No completed corridor experiments found in %s.',outputRoot);
summary = vertcat(rows{1:rowCount});
writetable(summary,fullfile(outputRoot,'eclassCorridorExperiments.csv'));
disp(summary(:,{'MuLeft','MuRight','Experiment','Outcome','StopDistance_m','FirstExitDistance_m', ...
    'MinBodyClearance_m','MinRectClearance_m','PeakSlip','LowBrakeTime_s','RepairedAccepted','FeedbackSelected'}));
end

function row = summarizeRun(R,experiment,p)
U = R.run;
[metrics,~] = eclassCarSimDiagnostics(R,p);
outcome = "Timeout";
if R.summary.ComparableStop
    outcome = "ValidStop";
elseif isfinite(R.summary.TimeAtExit_s)
    outcome = "CorridorExit";
end
if isfield(U,'corridorTrigger')
    active = U.corridorTrigger.Active;
    activation = U.CorridorActivationTime_s;
else
    active = true(height(U.solver),1);
    activation = U.t(1);
end
repaired = 0;
feedback = 0;
if any(active)
    steps = eclassCorridorDiagnostics(R,active);
    if ismember('CandidateRepair_m',steps.Properties.VariableNames)
        tolerance = R.options.solver.ConstraintTolerance*R.options.scales.ey;
        repaired = nnz(steps.Accepted & steps.CandidateRepair_m>tolerance);
        feedback = nnz(steps.SelectedPlan=="feedback");
    end
end
rectClearance = metrics.MinBodyClearance_m;
if R.road.curvature ~= 0
    % Exact inner and outer radii of the same rectangular body envelope.
    radius = 1/abs(R.road.curvature);
    centerDistance = radius-sign(R.road.curvature)*U.x(9,:);
    along = abs(centerDistance.*sin(U.x(10,:)));
    across = abs(centerDistance.*cos(U.x(10,:)));
    halfWidth = p.bodyWidth/2;
    outerRadius = hypot(along+p.bodyHalfLength,across+halfWidth);
    innerRadius = hypot(max(along-p.bodyHalfLength,0),max(across-halfWidth,0));
    rectClearance = R.road.halfWidth-max([outerRadius-radius,radius-innerRadius]);
end
row = table(R.summary.Case,R.road.muLeft,R.road.muRight,experiment,outcome, ...
    metrics.StopDistance_m,metrics.DistanceAtExit_m,R.summary.TimeAtExit_s,R.summary.RawDistance_m, ...
    metrics.MinBodyClearance_m,rectClearance,metrics.PeakSlip,metrics.TimeSlipAbove040_s, ...
    metrics.TimeNmpcBrakeRequestBelow100Nm_s,activation,R.summary.HandoverTime_s, ...
    nnz(active),nnz(~U.solver.Accepted(active)),repaired,feedback, ...
    'VariableNames',{'Case','MuLeft','MuRight','Experiment','Outcome','StopDistance_m', ...
    'FirstExitDistance_m','FirstExitTime_s','RawDistance_m','MinBodyClearance_m','MinRectClearance_m','PeakSlip', ...
    'TimeSlipAbove040_s','LowBrakeTime_s','ActivationTime_s','HandoverTime_s', ...
    'ActiveSolves','RejectedActiveSolves','RepairedAccepted','FeedbackSelected'});
end

function verifyMatched(B,R,experiment)
baseOptions = B.options;
runOptions = R.options;
if experiment == "always_on"
    baseOptions = rmfield(baseOptions,'corridorTrigger');
else
    preview = experiment == "repair_feedback_handover";
    feedback = experiment ~= "repair";
    newFields = {'repairCorridorSlack'};
    assert(runOptions.repairCorridorSlack && isfield(runOptions,'selectByClearance')==feedback && ...
        isfield(runOptions,'handoverClearance')==preview,'Unexpected controls in %s.',experiment);
    if feedback
        assert(runOptions.selectByClearance,'Clearance-based plan selection is inactive.');
        newFields{end+1} = 'selectByClearance';
    end
    if preview
        assert(runOptions.handoverClearance==0.10,'Unexpected handover reserve.');
        newFields{end+1} = 'handoverClearance';
    end
    runOptions = rmfield(runOptions,newFields);
end
solverFields = properties(B.options.solver);
sameSolver = all(cellfun(@(name)isequaln(B.options.solver.(name),R.options.solver.(name)),solverFields));
assert(isequal(B.road,R.road) && B.summary.Case==R.summary.Case && B.run.mode==R.run.mode && ...
    norm(R.run.signals(:,1)-B.run.signals(:,1),inf)<1e-6 && ...
    abs(R.summary.FrontCommand_deg-B.summary.FrontCommand_deg)<1e-8 && sameSolver && ...
    isequaln(rmfield(baseOptions,'solver'),rmfield(runOptions,'solver')), ...
    'Unmatched CarSim initial conditions or settings for %s, %s.',R.summary.Case,experiment);
end
