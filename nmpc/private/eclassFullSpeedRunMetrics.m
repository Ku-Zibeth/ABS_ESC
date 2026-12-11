function [row,T] = eclassFullSpeedRunMetrics(R,policy,p)
%ECLASSFULLSPEEDRUNMETRICS Apply one set of low-speed metrics to saved CarSim runs.
U = R.run;
t = U.t;
speed = 3.6*hypot(U.x(1,:),U.x(2,:));
clearance = eclassRectClearance(U.x,R.road,p);
[outcome,distance,minimum,exitTime,exitDistance] = eclassRectStopOutcome(R,p);
inCorridor = ~isfinite(exitTime) | t<=exitTime;
sample = 1+(0:height(U.solver)-1)*R.options.plantSubsteps;
if R.options.lowSpeedHandover==0
    assert(isnan(U.HandoverTime_s) && isequal(sample,find(mod(0:numel(t)-2,R.options.plantSubsteps)==0)) && ...
        isequal(sample,[U.diagnostics.sample]),'Full-speed NMPC did not run at every control instant.');
end
below12 = find(speed<=12,1);
t12 = NaN;
distance12 = NaN;
min12 = NaN;
if ~isempty(below12)
    i = below12;
    fraction = (speed(i-1)-12)/(speed(i-1)-speed(i));
    t12 = t(i-1)+fraction*(t(i)-t(i-1));
    distance12 = U.distance(end)-interp1(t,U.distance,t12);
    min12 = min(clearance(i:end));
end
active12 = speed<=12 & inCorridor;
steer = deg2rad(U.signals(15:18,:));
wheelSpeed = cos(steer).*(U.x(1,:)-p.yWheel.*U.x(3,:))+sin(steer).*(U.x(2,:)+p.xWheel.*U.x(3,:));
slip = -U.signals(19:22,:);
slip(~(wheelSpeed>p.absMinSpeed & active12)) = NaN;
[peak,index] = max(slip(:),[],'omitnan');
peakSpeed = NaN;
wheel = "";
if isfinite(peak)
    [wheelIndex,timeIndex] = ind2sub(size(slip),index);
    names = ["FL","FR","RL","RR"];
    wheel = names(wheelIndex);
    peakSpeed = speed(timeIndex);
end
timeAbove040 = sum(diff(t).*any(slip(:,1:end-1)>0.40,1));
predictionError = lowSpeedPredictionError(U,R.options,slip,sample);
actualTorque = sum(-U.signals(11:14,:),1);
lowBrake = sum(diff(t).*(active12(1:end-1) & actualTorque(1:end-1)<100));
below12Moves = speed(sample)<=12 & inCorridor(sample);
row = table(R.summary.Case,policy,R.road.muLeft,R.road.muRight,R.options.lowSpeedHandover*3.6, ...
    outcome,distance,U.distance(end),minimum,min12,exitTime,exitDistance,interp1(t,speed,exitTime), ...
    t12,t(end)-t12,distance12,lowBrake,peak,peakSpeed,wheel,timeAbove040,predictionError, ...
    U.HandoverTime_s,speed(sample(end)),nnz(below12Moves),nnz(U.solver.Accepted(below12Moves)), ...
    'VariableNames',{'Case','Policy','MuLeft','MuRight','HandoverSetting_kmh','Outcome', ...
        'StopDistance_m','RawDistance_m','MinRectClearance_m','MinClearanceAfter12_m','FirstExitTime_s', ...
        'FirstExitDistance_m','FirstExitSpeed_kmh','Crossing12Time_s','Time12ToStop_s','Distance12ToStop_m', ...
        'TimeBelow100NmBelow12BeforeExit_s','PeakActiveSlipBelow12','PeakSlipBelow12Speed_kmh', ...
        'PeakSlipBelow12Wheel','TimeSlipAbove040Below12_s','MeanAbsLowSlipError50ms', ...
        'HandoverTime_s','LastNmpcSpeed_kmh', ...
        'NmpcMovesBelow12BeforeExit','AcceptedMovesBelow12BeforeExit'});
if ~R.summary.ReachedStop
    row.Time12ToStop_s = NaN;
    row.Distance12ToStop_m = NaN;
end
row.MaxAbsEy_m = max(abs(U.x(9,:)));
row.LateralRmse_m = sqrt(trapz(t,U.x(9,:).^2)/(t(end)-t(1)));
row.PeakActiveSlipOverall = R.summary.PeakSlipAbsActive;
row.TimeSlipAbove040Overall_s = R.summary.TimeSlipAbove040_s;
row.TimeGuardActiveBelow12_s = sum(diff(t).*(active12(1:end-1) & any(U.guard(:,1:end-1),1)));
T = table(t.',speed.',clearance.',actualTorque.',max(slip,[],1,'omitnan').', ...
    'VariableNames',{'Time_s','Speed_kmh','Clearance_m','BrakeTorque_Nm','ActiveSlipBelow12'});
end

function error = lowSpeedPredictionError(U,opt,slip,sample)
error = NaN;
if ~isfield(U,'diagnostics'), return; end
target = min(sample+opt.plantSubsteps,numel(U.t));
valid = abs(U.t(target)-U.t(sample)-opt.sampleTime)<1e-9;
if isfinite(U.HandoverTime_s), valid = valid & U.t(target)<=U.HandoverTime_s+1e-9; end
if ~any(valid), return; end
plans = {U.diagnostics(valid).prediction};
slipAtNextMove = cellfun(@(plan) plan.first.lambda(:,1),plans,'UniformOutput',false);
predicted = [slipAtNextMove{:}];
error = mean(abs(predicted-slip(:,target(valid))),'all','omitnan');
end
