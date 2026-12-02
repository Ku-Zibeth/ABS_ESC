function [row, comparison] = eclassCarSimDiagnostics(R, p)
%ECLASSCARSIMDIAGNOSTICS Summarize one logged NMPC run.
run = R.run;
record = run.diagnostics;
state = run.x;
time = run.t;
speed = 3.6*hypot(state(1,:),state(2,:));
clearance = R.road.halfWidth - eclassCorridorEdge(state,p);
steer = deg2rad(run.signals(15:18,:));
wheelSpeed = cos(steer).*(state(1,:)-p.yWheel.*state(3,:)) + ...
    sin(steer).*(state(2,:)+p.xWheel.*state(3,:));
slip = -run.signals(19:22,:);
eligible = wheelSpeed > p.absMinSpeed & (time <= R.summary.TimeAtExit_s | isnan(R.summary.TimeAtExit_s));
maskedSlip = slip;
maskedSlip(~eligible) = -Inf;
[peak, index] = max(maskedSlip(:));
[wheel, peakSample] = ind2sub(size(slip),index);
wheelNames = ["FL","FR","RL","RR"];

sample = [record.sample];
assert(isequal(sample,1+(0:height(run.solver)-1)*R.options.plantSubsteps), ...
    'Solver and prediction logs are out of alignment.');
parts = cat(3,record.parts);
cost = vertcat(record.cost);
assert(all(abs(reshape(sum(parts,1),2,[]).'-cost) < 1e-9*(1+abs(cost)),'all'), ...
    'Logged components do not reproduce the rollout costs.');
termNames = {'Path','Course','Beta','Yaw','Rear','Stability','Corridor','Slip','Slew','Distance'};
delta = reshape(parts(:,1,:)-parts(:,2,:),numel(termNames),[]).';
comparison.costDelta = [table(time(sample).',cost(:,1),cost(:,2),run.solver.ExitFlag,run.solver.Iterations, ...
    'VariableNames',{'Time_s','SelectedCost','FallbackCost','ExitFlag','Iterations'}), ...
    array2table(delta,'VariableNames',termNames)];
if isfield(record,'feedbackBaseline')
    feedback = [record.feedbackBaseline];
    feedbackCost = [feedback.cost].';
    feedbackParts = [feedback.parts];
    assert(all(abs(sum(feedbackParts,1).'-feedbackCost)<1e-9*(1+abs(feedbackCost))), ...
        'Logged components do not reproduce the feedback baseline cost.');
    selectedParts = reshape(parts(:,1,:),numel(termNames),[]);
    original = [record.prediction];
    originalPeaks = reshape([original.peakSlip],2,[]).';
    updated = [feedback.prediction];
    comparison.feedbackCostDelta = [table(time(sample).',cost(:,1),cost(:,2),feedbackCost, ...
        originalPeaks(:,1),originalPeaks(:,2),[updated.peakSlip].', ...
        'VariableNames',{'Time_s','SelectedCost','FallbackCost','FeedbackCost', ...
        'SelectedPeakSlip','FallbackPeakSlip','FeedbackPeakSlip'}), ...
        array2table((selectedParts-feedbackParts).','VariableNames',termNames)];
end
absRequest = [record.abs];
absDycRequest = [record.absDyc];
comparison.brakeRequests = table(time(sample).', absRequest(2:5,:).',absDycRequest(2:5,:).', ...
    run.requested(2:5,sample).',-run.signals(11:14,sample).', ...
    'VariableNames',{'Time_s','ABS_Nm','ABSDYC_Nm','NMPC_Nm','CarSim_Nm'});

next = min(sample+R.options.plantSubsteps,numel(time));
aligned = abs(time(next)-time(sample)-R.options.sampleTime)<1e-9 & ...
    (isnan(run.HandoverTime_s) | time(next)<=run.HandoverTime_s+1e-9);
next = next(aligned);
predictions = [record(aligned).prediction];
first = [predictions.first];
predictedSlip = [first.lambda];
predictedFx = [first.Fx];
predictedFy = [first.Fy];
predictedFz = [first.Fz];
predictedYawLong = [first.yawLong];
predictedYawLat = [first.yawLat];
predictionColumns = 1:2:size(predictedSlip,2); % Selected sequence, followed by fallback.
predictionError = predictedSlip(:,predictionColumns) - slip(:,next);
fx = run.signals(47:50,next);
fy = run.signals(51:54,next);
fxBody = cos(steer(:,next)).*fx - sin(steer(:,next)).*fy;
fyBody = sin(steer(:,next)).*fx + cos(steer(:,next)).*fy;
comparison.oneStep = table(time(sample(aligned)).',time(next).', ...
    predictedSlip(:,predictionColumns).',slip(:,next).', ...
    predictedFx(:,predictionColumns).',fx.',predictedFy(:,predictionColumns).',fy.', ...
    predictedFz(:,predictionColumns).',run.signals(23:26,next).', ...
    predictedYawLong(predictionColumns).',-sum(p.yWheel.*fxBody,1).', ...
    predictedYawLat(predictionColumns).',sum(p.xWheel.*fyBody,1).', ...
    'VariableNames',{'SolveTime_s','MeasuredTime_s','PredSlip','CarSimSlip', ...
    'PredFx_N','CarSimFx_N','PredFy_N','CarSimFy_N','PredFz_N','CarSimFz_N', ...
    'PredYawLong_Nm','CarSimYawLong_Nm','PredYawLat_Nm','CarSimYawLat_Nm'});

above = any(maskedSlip(:,1:end-1)>0.40,1);
active = isnan(run.HandoverTime_s) | time(1:end-1) < run.HandoverTime_s;
lowBrake = active & any(eligible(:,1:end-1),1) & sum(run.requested(2:5,1:end-1),1)<100;
row = table(R.summary.Case,R.summary.Mode,R.summary.ComparableDistance_m,R.summary.DistanceAtExit_m, ...
    min(clearance),peak,wheelNames(wheel),speed(peakSample),time(peakSample), ...
    sum(diff(time).*above),sum(diff(time).*lowBrake), run.HandoverTime_s, ...
    mean(abs(predictionError(eligible(:,next)))),nnz(run.solver.ExitFlag==0),height(run.solver), ...
    'VariableNames',{'Case','Mode','StopDistance_m','DistanceAtExit_m','MinBodyClearance_m', ...
    'PeakSlip','PeakWheel','PeakSlipSpeed_kmh','PeakSlipTime_s','TimeSlipAbove040_s', ...
    'TimeNmpcBrakeRequestBelow100Nm_s','HandoverTime_s','MeanAbsSlipError50ms','ZeroExitFlags','SolverCalls'});
end
