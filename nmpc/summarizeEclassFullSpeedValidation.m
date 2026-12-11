function pairs = summarizeEclassFullSpeedValidation(outputRoot,requireComplete)
%SUMMARIZEECLASSFULLSPEEDVALIDATION Pair the ten geometry and brake-rate trials.
arguments
    outputRoot (1,1) string = fullfile(fileparts(mfilename('fullpath')), ...
        'results','carsim_nmpc_full_speed_rect_rise')
    requireComplete (1,1) logical = true
end
results = fullfile(fileparts(mfilename('fullpath')),'results');
plan = readtable(fullfile(outputRoot,'eclassFullSpeedValidationPlan.csv'),'TextType','string');
assert(height(plan)==10 && numel(unique(plan.Case))==10 && ...
    nnz(plan.Group=="Retest")==3 && nnz(plan.Group=="Sample")==7,'Unexpected full-speed validation plan.');
frozenMode = "NMPC_wheel_corridor_triggered_repair_feedback_handover";
fullMode = "NMPC_full_speed_wheel_corridor_triggered_repair_feedback_handover";
gridMode = fullMode+"_reserve0.075_guard340_grip_guardstart34";
candidateMode = fullMode+"_guard340_grip_rect_rise0.35";
p = eclass7DoFParameters();
rows = cell(height(plan),1);
for k = 1:height(plan)
    id = plan.Case(k);
    candidateFile = fullfile(outputRoot,id,candidateMode,'eclassCarSimResult.mat');
    if ~isfile(candidateFile), continue; end
    candidate = load(candidateFile,'result');
    R = candidate.result;
    frozen = load(fullfile(results,'carsim_mu_grid_v50_expert',id,frozenMode,'eclassCarSimResult.mat'),'result');
    grid = load(fullfile(results,'carsim_mu_grid_v50_full_speed',id,gridMode,'eclassCarSimResult.mat'),'result');
    assert(R.summary.Case==id && R.options.lowSpeedHandover==0 && ...
        R.options.exactCorridorGeometry && R.options.lowSpeedBrakeRiseScale==0.35 && ...
        R.options.corridorReserve==0.05 && R.options.corridorTrigger==0.08 && ...
        R.options.scaleGuardWithGrip && R.options.lowSpeedGuardSlip==0.34 && ...
        ~isfield(R.options,'lowSpeedGuardStart_kmh'),'Unexpected candidate settings in %s.',id);
    verifyPair(frozen.result,R);
    verifyPair(grid.result,R);
    row = [plan(k,:),metrics(frozen.result,"Frozen",p),metrics(grid.result,"Grid",p),metrics(R,"Candidate",p)];
    row.RiseLimitedSamples = verifyCandidate(R,p);
    row.DeltaStopVsGrid_m = row.CandidateStopDistance_m-row.GridStopDistance_m;
    row.DeltaStopVsFrozen_m = row.CandidateStopDistance_m-row.FrozenStopDistance_m;
    row.DeltaClearanceVsGrid_m = row.CandidateMinRectClearance_m-row.GridMinRectClearance_m;
    rows{k} = row;
end
done = ~cellfun(@isempty,rows);
assert(any(done),'No candidate results found.');
assert(~requireComplete || all(done),'Missing candidate results for %s.',join(plan.Case(~done),', '));
pairs = vertcat(rows{done});
writetable(pairs,fullfile(outputRoot,'eclassFullSpeedValidation.csv'));
disp(pairs(:,{'Case','Group','CandidateOutcome','CandidateStopDistance_m','CandidateMinRectClearance_m', ...
    'CandidatePeakActiveSlipOverall','CandidateTimeSlipAbove040Overall_s','CandidateTimeSlipAbove040Below6_s', ...
    'DeltaStopVsGrid_m','DeltaStopVsFrozen_m','RiseLimitedSamples'}));
end

function verifyPair(A,B)
assert(isequal(A.road,B.road) && A.options.initialSpeed==B.options.initialSpeed && ...
    A.summary.FrontCommand_deg==B.summary.FrontCommand_deg && ...
    isequal(A.run.signals(:,1),B.run.signals(:,1)), ...
    'Mismatched test inputs in %s.',B.summary.Case);
end

function selected = metrics(R,prefix,p)
[row,trace] = eclassFullSpeedRunMetrics(R,prefix,p);
selected = row(:,{'Outcome','StopDistance_m','MinRectClearance_m','LateralRmse_m','FirstExitSpeed_kmh', ...
    'PeakActiveSlipOverall','TimeSlipAbove040Overall_s','PeakActiveSlipBelow12','TimeSlipAbove040Below12_s'});
low = trace.Speed_kmh(1:end-1)<=6 & trace.ActiveSlipBelow12(1:end-1)>.40;
selected.TimeSlipAbove040Below6_s = sum(diff(trace.Time_s).*low);
selected.ClearanceAt12_m = interp1(trace.Time_s,trace.Clearance_m,row.Crossing12Time_s);
selected.DistanceBefore12_m = interp1(trace.Time_s,R.run.distance,row.Crossing12Time_s);
selected.Distance12ToStop_m = row.Distance12ToStop_m;
selected.Properties.VariableNames = cellstr(prefix+string(selected.Properties.VariableNames));
end

function limited = verifyCandidate(R,p)
U = R.run;
[status,distance,clearance,exitTime] = eclassRectStopOutcome(R,p);
assert((status=="ValidStop")==R.summary.ComparableStop && ...
    isequaln(distance,R.summary.ComparableDistance_m) && isequaln(exitTime,R.summary.TimeAtExit_s) && ...
    max(0,-clearance)==R.summary.CorridorOver_m,'The reported stop did not use circular-road geometry.');
prediction = [U.diagnostics.prediction];
firstClearance = reshape(eclassRectClearance([prediction.firstState],R.road,p),2,[]).';
minClearance = vertcat(prediction.minimumClearance);
assert(all(minClearance<=firstClearance+1e-10,'all'),'A saved prediction used inconsistent corridor geometry.');
inactive = ~U.corridorTrigger.Active;
assert(isequal(U.corridorTrigger.ProposalClearance_m(inactive),minClearance(inactive,1)), ...
    'The trigger did not use the logged prediction.');

% The last integration state is interpolated to the 1 km/h stop event.
sample = 1:size(U.x,2)-2;
x = U.x(:,sample);
steer = deg2rad(U.signals(15:18,sample));
vx = cos(steer).*(x(1,:)-p.yWheel.*x(3,:))+sin(steer).*(x(2,:)+p.xWheel.*x(3,:));
Fx = U.signals(47:50,sample);
dt = R.options.sampleTime/R.options.plantSubsteps;
normal = eclassBrakeTorqueStep(x(12:15,:),U.requested(2:5,sample),Fx,vx,U.guard(:,sample),p,dt);
p.lowSpeedBrakeRiseScale = R.options.lowSpeedBrakeRiseScale;
expected = eclassBrakeTorqueStep(x(12:15,:),U.requested(2:5,sample),Fx,vx,U.guard(:,sample),p,dt);
assert(max(abs(U.x(12:15,sample+1)-expected),[],'all')<1e-8,'Applied torques disagree with the shared brake limit.');
limited = nnz(any(expected<normal-1e-8,1));
end
