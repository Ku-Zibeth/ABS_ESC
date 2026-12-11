function pairs = summarizeEclassBrakeYawBalance(outputRoot, options)
%SUMMARIZEECLASSBRAKEYAWBALANCE Compare the matched shared brake limit trial.
arguments
    outputRoot (1,1) string = fullfile(fileparts(mfilename('fullpath')), ...
        'results','carsim_nmpc_corridor_recovery')
    options.Comparison (1,1) string {mustBeMember(options.Comparison,["Fixed","Adaptive"])} = "Fixed"
end
plan = readtable(fullfile(outputRoot,'eclassBrakeYawBalancePlan.csv'), ...
    'Delimiter',',','ReadVariableNames',true,'TextType','string');
variant = "NMPC_full_speed_wheel_corridor_triggered_repair_feedback_handover_reserve0.075_guard340_grip_guardstart34";
archive = fullfile(outputRoot,'..','carsim_mu_grid_v60_v70_full_speed');
adaptive = options.Comparison=="Adaptive";
p = eclass7DoFParameters();
rows = cell(height(plan),1);
for k = 1:height(plan)
    id = plan.Case(k);
    speed = extractAfter(id,'_v_');
    fixedPath = fullfile(outputRoot,id,variant+"_yawbalance",'eclassCarSimResult.mat');
    if adaptive
        A = load(fixedPath,'result');
        B = load(fullfile(outputRoot,id,variant+"_slipw12_yawadaptive",'eclassCarSimResult.mat'),'result');
        candidateOptions = rmfield(B.result.options,{'solver','brakeYawRelaxation'});
    else
        A = load(fullfile(archive,"v"+speed,id,variant,'eclassCarSimResult.mat'),'result');
        B = load(fixedPath,'result');
        candidateOptions = rmfield(B.result.options,{'solver','brakeYawBalance'});
    end
    R = A.result;
    S = B.result;
    enabled = sign(S.road.curvature)*(S.road.muLeft-S.road.muRight)>0;
    assert(R.summary.Case==id && S.summary.Case==id && S.options.brakeYawBalance==enabled && ...
        isequaln(rmfield(R.options,'solver'),candidateOptions) && ...
        isequal(R.road,S.road) && isequal(R.curveOrigin,S.curveOrigin) && ...
        R.nativeStep==S.nativeStep && isequal(R.run.signals(:,1),S.run.signals(:,1)), ...
        'The yaw balance trial differs from its baseline in %s.',id);
    a = eclassFullSpeedRunMetrics(R,"Grid",p);
    b = eclassFullSpeedRunMetrics(S,"YawBalance",p);
    if ~enabled
        assert(isequal(R.run.x,S.run.x) && isequal(R.run.requested,S.run.requested), ...
            'The disabled yaw balance changed the nominal trajectory in %s.',id);
    end
    [measuredA,proxyA,forceA] = firstSecondBraking(R,p);
    [measuredB,proxyB,forceB] = firstSecondBraking(S,p);
    endSpeedA = 3.6*hypot(R.run.x(1,end),R.run.x(2,end));
    endSpeedB = 3.6*hypot(S.run.x(1,end),S.run.x(2,end));
    rows{k} = table(id,str2double(speed),enabled,a.Outcome,b.Outcome,a.StopDistance_m,b.StopDistance_m, ...
        a.MinRectClearance_m,b.MinRectClearance_m,a.FirstExitTime_s,b.FirstExitTime_s, ...
        a.FirstExitSpeed_kmh,b.FirstExitSpeed_kmh,endSpeedA,endSpeedB, ...
        measuredA,measuredB,proxyA,proxyB,forceA,forceB,b.LastNmpcSpeed_kmh, ...
        'VariableNames',{'Case','NominalSpeed_kmh','Enabled','BaselineOutcome','YawBalanceOutcome', ...
        'BaselineStop_m','YawBalanceStop_m','BaselineClearance_m','YawBalanceClearance_m', ...
        'BaselineFirstExitTime_s','YawBalanceFirstExitTime_s', ...
        'BaselineFirstExitSpeed_kmh','YawBalanceFirstExitSpeed_kmh', ...
        'BaselineEndSpeed_kmh','YawBalanceEndSpeed_kmh', ...
        'BaselineInwardMomentFirstSecond_Nm','YawBalanceInwardMomentFirstSecond_Nm', ...
        'BaselineTorqueProxyFirstSecond_Nm','YawBalanceTorqueProxyFirstSecond_Nm', ...
        'BaselineMeanLongForceFirstSecond_N','YawBalanceMeanLongForceFirstSecond_N','LastNmpcSpeed_kmh'});
    if adaptive
        assert(R.options.weights.slip==12 && S.options.weights.slip==12 && ...
            R.options.lowSpeedHandover==0 && S.options.lowSpeedHandover==0, ...
            'The yaw limit comparison requires full-speed NMPC and slip weight 12.');
        [maxLimit,extraBrakeTime] = validateAdaptiveBrakeLimit(S,p);
        rows{k}.Properties.VariableNames = replace(string(rows{k}.Properties.VariableNames), ...
            ["Baseline","YawBalance"],["Fixed","Adaptive"]);
        rows{k}.StopDelta_m = b.StopDistance_m-a.StopDistance_m;
        rows{k}.StopDeltaBelow12_m = NaN;
        if isfinite(rows{k}.StopDelta_m)
            rows{k}.StopDeltaBelow12_m = b.Distance12ToStop_m-a.Distance12ToStop_m;
        end
        rows{k}.FixedPeakActiveSlip = a.PeakActiveSlipOverall;
        rows{k}.AdaptivePeakActiveSlip = b.PeakActiveSlipOverall;
        rows{k}.AdaptiveMaxLimit_Nm = maxLimit;
        rows{k}.AdaptiveExtraBrakeTime_s = extraBrakeTime;
    end
end
pairs = vertcat(rows{:});
if adaptive
    writetable(pairs,fullfile(outputRoot,'eclassBrakeYawAdaptivePaired.csv'));
    disp(pairs(:,{'Case','FixedOutcome','AdaptiveOutcome','AdaptiveClearance_m','FixedStop_m', ...
        'AdaptiveStop_m','StopDelta_m','AdaptiveExtraBrakeTime_s'}));
else
    writetable(pairs,fullfile(outputRoot,'eclassBrakeYawBalancePaired.csv'));
    disp(pairs(:,{'Case','BaselineOutcome','YawBalanceOutcome','YawBalanceClearance_m', ...
        'BaselineInwardMomentFirstSecond_Nm','YawBalanceInwardMomentFirstSecond_Nm'}));
end
end

function [maxLimit,extraBrakeTime] = validateAdaptiveBrakeLimit(R,p)
maxLimit = 0;
extraBrakeTime = 0;
if ~R.options.brakeYawBalance, return; end
U = R.run;
sample = 1:size(U.x,2)-2; % The last state may be interpolated to the stop event.
x = U.x(:,sample);
steer = deg2rad(U.signals(15:18,sample));
vx = cos(steer).*(x(1,:)-p.yWheel.*x(3,:))+sin(steer).*(x(2,:)+p.xWheel.*x(3,:));
Fx = U.signals(47:50,sample);
dt = R.options.sampleTime/R.options.plantSubsteps;
p.brakeYawBalanceSide = sign(R.road.curvature);
fixed = eclassBrakeTorqueStep(x(12:15,:),U.requested(2:5,sample),Fx,vx,U.guard(:,sample),p,dt);
p.brakeYawRelaxation = R.options.brakeYawRelaxation;
expected = eclassBrakeTorqueStep(x(12:15,:),U.requested(2:5,sample),Fx,vx,U.guard(:,sample),p,dt,x,R.road);
assert(all(abs(U.x(12:15,sample+1)-expected)<1e-8,'all'), ...
    'Applied torques disagree with the adaptive brake limit.');
maxLimit = max(eclassBrakeYawMomentLimit(x,R.road,p,p.brakeYawRelaxation));
extraBrakeTime = dt*nnz(any(expected>fixed+1e-8,1));
end

function [measured,proxy,force] = firstSecondBraking(R,p)
U = R.run;
samples = U.t<=1;
steer = deg2rad(U.signals(15:18,samples));
fx = cos(steer).*U.signals(47:50,samples)-sin(steer).*U.signals(51:54,samples);
lever = sign(R.road.curvature)*p.yWheel;
measured = max([0,-lever.'*fx]);
proxy = max([0,(lever./p.radius).'*U.x(12:15,samples)]);
force = mean(sum(fx,1));
end
