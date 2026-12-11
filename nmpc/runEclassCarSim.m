function result = runEclassCarSim(caseId, mode, outputRoot, handoverSpeed_kmh, recordDiagnostics, predictionSubsteps, predictionVariant, handoverClearance_m, corridorReserve_m, corridorTrigger_m, experiment, studentModelFile, mlpExperiment, fullSpeedDesign)
%RUNECLASSCARSIM Compare the five-input NMPC with baselines on CarSim 2024.1.
% Call once per MATLAB process. The output contains the generated .sim/.par,
% native solver results, controller requests, measured forces, and stop outcome.
% An explicit handover speed runs an NMPC ablation in a separate directory.
% Use zero to retain NMPC through the simulation's stop-speed criterion.
% LowSpeedPredictionSubsteps refines each solve that starts below its speed threshold.
% LowSpeedGuardSlip blends the actuator's slip threshold from 12 to 6 km/h.
% LowSpeedGuardStart_kmh changes where that blend begins.
% ScaleGuardWithGrip scales that adjustment using the higher road coefficient.
% CorridorReserveRiskCap_m blends the corridor reserve as body clearance drops.
% ExactCorridorGeometry uses the circular-road envelope for prediction and scoring.
% LowSpeedBrakeRiseScale limits torque recovery at low wheel ground speed.
% SlipCostWeight varies the full-speed NMPC soft slip penalty independently.
% DualStart adds a tire-force seed to each full-speed NMPC solve.
% EntryCheckOnly returns the pre-brake state without running the brake controller.
% CorridorRecovery enables early rectangular clearance and a recovery seed.
% BrakeYawBalance limits inward brake torque imbalance when the inboard side has more grip.
% BrakeYawAdaptive relaxes that limit when clearance and inward yaw error allow it.
% "NMPC 2WS" fixes rear steering at zero. Set recordDiagnostics for P0 logs.
% With diagnostics enabled, Solve_s includes re-evaluation of the saved plan.
% An explicit predictionSubsteps value runs a separate discretization test.
% "wheel" checks the predicted wheel residual. "wheel_handover" also previews
% the latched ABS+DYC handover with a 0.10 m predicted body-clearance reserve.
% Pass handoverClearance_m to vary that reserve in a separate experiment.
% "wheel_corridor" adds a horizon-wide body constraint with one common slack.
% "wheel_corridor_triggered" activates it when the wheel plan's predicted
% clearance reaches corridorTrigger_m, then keeps it active until handover.
% Corridor experiments add slack repair, then clearance-based plan selection
% with feedback fallback, then ABS+DYC handover preview.
% A case ID such as muL_020_muR_100_v_050 sets the two nominal road coefficients
% in hundredths and the initial speed in km/h.
% "MLP" loads studentModelFile for the pre-handover command requests.
% "collect" and "guarded" add the clearance preview and NMPC fallback.
% "collect" queries the expert throughout the predictive phase.
% "collect_unassisted" queries without fallback and stops at a rectangular-body exit.
arguments
    caseId (1,1) string
    mode (1,1) string
    outputRoot (1,1) string = fullfile(fileparts(mfilename('fullpath')), 'results', 'carsim_validation')
    handoverSpeed_kmh (1,1) double = NaN
    recordDiagnostics (1,1) logical = false
    predictionSubsteps (1,1) double = NaN
    predictionVariant (1,1) string {mustBeMember(predictionVariant, ...
        ["legacy","wheel","wheel_handover","wheel_corridor","wheel_corridor_triggered"])} = "legacy"
    handoverClearance_m (1,1) double = NaN
    corridorReserve_m (1,1) double = NaN
    corridorTrigger_m (1,1) double = NaN
    experiment (1,1) string {mustBeMember(experiment, ...
        ["baseline","repair","repair_feedback","repair_feedback_handover"])} = "baseline"
    studentModelFile (1,1) string = ""
    mlpExperiment (1,1) string {mustBeMember(mlpExperiment, ...
        ["plain","collect","guarded","collect_unassisted"])} = "plain"
    fullSpeedDesign.LowSpeedPredictionSubsteps (1,1) double {mustBeNonnegative,mustBeInteger} = 0
    fullSpeedDesign.LowSpeedPredictionThreshold_kmh (1,1) double {mustBePositive,mustBeFinite} = 16
    fullSpeedDesign.LowSpeedGuardSlip (1,1) double {mustBeNonnegative,mustBeFinite} = 0
    fullSpeedDesign.LowSpeedGuardStart_kmh (1,1) double {mustBeFinite} = 12
    fullSpeedDesign.ScaleGuardWithGrip (1,1) logical = false
    fullSpeedDesign.CorridorReserveRiskCap_m (1,1) double = NaN
    fullSpeedDesign.CorridorReserveRiskBand_m (1,2) double = [0.22,0.08]
    fullSpeedDesign.ExactCorridorGeometry (1,1) logical = false
    fullSpeedDesign.LowSpeedBrakeRiseScale (1,1) double {mustBePositive,mustBeLessThanOrEqual(fullSpeedDesign.LowSpeedBrakeRiseScale,1)} = 1
    fullSpeedDesign.SlipCostWeight (1,1) double = NaN
    fullSpeedDesign.DualStart (1,1) logical = false
    fullSpeedDesign.EntryCheckOnly (1,1) logical = false
    fullSpeedDesign.CorridorRecovery (1,1) logical = false
    fullSpeedDesign.BrakeYawBalance (1,1) logical = false
    fullSpeedDesign.BrakeYawAdaptive (1,1) logical = false
end
assert(ismember(mode,["ABS","ABS+DYC","NMPC","NMPC 2WS","MLP"]),'Unknown controller mode.');
useNmpc = ismember(mode,["NMPC","NMPC 2WS"]);
useMlp = mode == "MLP";
useHandover = useNmpc || useMlp;
assistMlp = mlpExperiment~="plain";
unassistedCollection = mlpExperiment=="collect_unassisted";
guardMlp = assistMlp && ~unassistedCollection;
collectMlp = mlpExperiment=="collect" || unassistedCollection;
assert(useMlp==(strlength(studentModelFile)>0),'Provide a model file for MLP mode.');
assert(~assistMlp || (useMlp && predictionVariant=="wheel_corridor_triggered" && ...
    experiment=="repair_feedback_handover"),'MLP assistance requires the improved triggered corridor expert.');
recordDiagnostics = recordDiagnostics && useNmpc;
triggeredCorridor = predictionVariant=="wheel_corridor_triggered";
usesCorridor = triggeredCorridor || predictionVariant=="wheel_corridor";
recordTrigger = triggeredCorridor && useNmpc;
[road,opt] = eclassSplitMuScenario();
if mode == "NMPC 2WS"
    opt.rearSteering = false;
end
switch caseId
    case "strong_split"
        road.muLeft = 0.20; road.muRight = 1.00;
    case "strong_split_reversed"
        road.muLeft = 1.00; road.muRight = 0.20;
    case "uniform_high"
        road.muLeft = 0.85; road.muRight = 0.85;
    case "uniform_low"
        road.muLeft = 0.30; road.muRight = 0.30;
    case "uniform_low_020"
        road.muLeft = 0.20; road.muRight = 0.20;
        opt.initialSpeed = 50/3.6;
        opt.distanceScale = opt.initialSpeed^2/(2*opt.tailDecel);
    case "near_uniform_left_low"
        road.muLeft = 0.80; road.muRight = 0.90;
    case "near_uniform_right_low"
        road.muLeft = 0.90; road.muRight = 0.80;
    otherwise
        grid = regexp(char(caseId),'^muL_(\d{3})_muR_(\d{3})_v_(\d{3})$','tokens','once');
        assert(~isempty(grid),'Unknown CarSim test case: %s.',caseId);
        values = str2double(grid);
        assert(all(values(1:2)>=20 & values(1:2)<=100) && values(3)>opt.stopSpeed*3.6, ...
            'Grid friction must be between 0.20 and 1.00 and speed must exceed the stopping threshold.');
        road.muLeft = values(1)/100;
        road.muRight = values(2)/100;
        opt.initialSpeed = values(3)/3.6;
        opt.distanceScale = opt.initialSpeed^2/(2*opt.tailDecel);
end
p = eclass7DoFParameters();
modeDirectory = replace(mode,["+"," "],"_");
if ~isnan(handoverSpeed_kmh)
    assert(useNmpc && isfinite(handoverSpeed_kmh) && ...
        (handoverSpeed_kmh==0 || (handoverSpeed_kmh >= p.absMinSpeed*3.6-1e-8 && ...
        handoverSpeed_kmh < opt.initialSpeed*3.6)), ...
        'Select zero for full-speed NMPC or a handover speed between the ABS cutoff and the initial speed.');
    opt.lowSpeedHandover = handoverSpeed_kmh/3.6;
    if handoverSpeed_kmh==0
        modeDirectory = modeDirectory + "_full_speed";
    else
        modeDirectory = modeDirectory + "_handover_" + string(handoverSpeed_kmh);
    end
end
assert(~useHandover || opt.initialSpeed>opt.lowSpeedHandover,'Braking must start above the handover speed.');
if useMlp
    data = load(studentModelFile,'model');
    student = data.model;
    assert(opt.sampleTime==student.sampleTime && opt.lowSpeedHandover==student.handoverSpeed && ...
        opt.initialSpeed==student.initialSpeed && road.curvature==student.curvature && ...
        isequal(student.actionScale,[p.rearMax;p.brakeMax]),'CarSim setup differs from the MLP training domain.');
    modeDirectory = modeDirectory + "_" + student.id;
end
if ~isnan(predictionSubsteps)
    assert(useNmpc && isfinite(predictionSubsteps) && predictionSubsteps>0 && ...
        predictionSubsteps==fix(predictionSubsteps), 'Select a positive integer NMPC prediction substep count.');
    opt.predictionSubsteps = predictionSubsteps;
    opt.compareFeedbackBaseline = recordDiagnostics;
    modeDirectory = modeDirectory + "_pred" + string(predictionSubsteps);
end
if predictionVariant ~= "legacy"
    assert(useNmpc || assistMlp,'Select a controller with NMPC for a prediction variant.');
    opt.wheelResidualTolerance = 1e-3; % rad/s at each accepted wheel substep.
    opt.compareFeedbackBaseline = recordDiagnostics;
    modeDirectory = modeDirectory + "_" + predictionVariant;
    if predictionVariant == "wheel_handover"
        opt.handoverClearance = 0.10;
    elseif usesCorridor
        opt.corridorReserve = 0.05;
        opt.corridorSlackWeight = 200; % Linear price per ey-scale of relaxed reserve.
    end
end
if experiment ~= "baseline"
    assert(usesCorridor,'Select a corridor variant for this experiment.');
    opt.repairCorridorSlack = true;
    if experiment ~= "repair"
        opt.selectByClearance = true;
    end
    if experiment == "repair_feedback_handover"
        opt.handoverClearance = 0.10;
    end
    modeDirectory = modeDirectory + "_" + experiment;
end
if ~isnan(handoverClearance_m)
    assert(isfield(opt,'handoverClearance') && isfinite(handoverClearance_m) && handoverClearance_m>=0, ...
        'Set a nonnegative clearance reserve in a variant with handover preview.');
    opt.handoverClearance = handoverClearance_m;
    modeDirectory = modeDirectory + "_margin" + string(handoverClearance_m);
end
if ~isnan(corridorReserve_m)
    assert(usesCorridor && isfinite(corridorReserve_m) && corridorReserve_m>=0, ...
        'Set a nonnegative body reserve in a corridor variant.');
    opt.corridorReserve = corridorReserve_m;
    modeDirectory = modeDirectory + "_reserve" + string(corridorReserve_m);
end
if ~isnan(fullSpeedDesign.CorridorReserveRiskCap_m)
    cap = fullSpeedDesign.CorridorReserveRiskCap_m;
    band = fullSpeedDesign.CorridorReserveRiskBand_m;
    assert(handoverSpeed_kmh==0 && usesCorridor && isfinite(cap) && cap>opt.corridorReserve && ...
        all(isfinite(band)) && band(1)>band(2) && band(2)>=0, ...
        'Risk-based reserve requires full-speed corridor NMPC, a higher cap, and a decreasing clearance band.');
    opt.corridorReserveRiskCap_m = cap;
    opt.corridorReserveRiskBand_m = band;
    modeDirectory = modeDirectory+"_riskcap"+string(cap)+"_c"+join(string(band),"_");
end
if fullSpeedDesign.LowSpeedPredictionSubsteps>0
    assert(handoverSpeed_kmh==0 && fullSpeedDesign.LowSpeedPredictionSubsteps>=opt.predictionSubsteps && ...
        fullSpeedDesign.LowSpeedPredictionThreshold_kmh<opt.initialSpeed*3.6, ...
        'Low-speed prediction refinement requires full-speed NMPC and a higher prediction resolution.');
    opt.lowSpeedPredictionSubsteps = fullSpeedDesign.LowSpeedPredictionSubsteps;
    opt.lowSpeedPredictionThreshold_kmh = fullSpeedDesign.LowSpeedPredictionThreshold_kmh;
    modeDirectory = modeDirectory + "_lowpred" + string(opt.lowSpeedPredictionSubsteps) + ...
        "_v" + string(opt.lowSpeedPredictionThreshold_kmh);
end
start = fullSpeedDesign.LowSpeedGuardStart_kmh;
assert(start==12 || (fullSpeedDesign.LowSpeedGuardSlip>0 && start>6), ...
    'A custom guard transition requires a slip threshold and a start speed above 6 km/h.');
if fullSpeedDesign.LowSpeedGuardSlip>0
    assert(handoverSpeed_kmh==0 && fullSpeedDesign.LowSpeedGuardSlip<p.absGuardSlip, ...
        'Low-speed guard calibration requires full-speed NMPC and a lower slip threshold.');
    opt.lowSpeedGuardSlip = fullSpeedDesign.LowSpeedGuardSlip;
    opt.scaleGuardWithGrip = fullSpeedDesign.ScaleGuardWithGrip;
    opt.effectiveLowSpeedGuardSlip = eclassLowSpeedGuardCalibration( ...
        road,p.absGuardSlip,opt.lowSpeedGuardSlip,opt.scaleGuardWithGrip);
    if opt.effectiveLowSpeedGuardSlip<p.absGuardSlip
        p.lowSpeedGuardSlip = opt.effectiveLowSpeedGuardSlip;
    end
    modeDirectory = modeDirectory + "_guard" + compose("%03d",round(1000*opt.lowSpeedGuardSlip));
    if opt.scaleGuardWithGrip, modeDirectory = modeDirectory+"_grip"; end
    if start~=12
        opt.lowSpeedGuardStart_kmh = start;
        p.lowSpeedGuardStart_kmh = start;
        modeDirectory = modeDirectory+"_guardstart"+string(start);
    end
end
if triggeredCorridor
    opt.corridorTrigger = 0.08;
    if ~isnan(corridorTrigger_m)
        assert(isfinite(corridorTrigger_m) && corridorTrigger_m>=0,'Set a nonnegative corridor trigger.');
        opt.corridorTrigger = corridorTrigger_m;
        modeDirectory = modeDirectory + "_trigger" + string(corridorTrigger_m);
    end
else
    assert(isnan(corridorTrigger_m),'Select wheel_corridor_triggered to set a corridor trigger.');
end
if fullSpeedDesign.ExactCorridorGeometry || fullSpeedDesign.CorridorRecovery
    assert(handoverSpeed_kmh==0 && usesCorridor,'Exact corridor geometry requires a full-speed corridor experiment.');
    opt.exactCorridorGeometry = true;
    modeDirectory = modeDirectory+"_rect";
end
if fullSpeedDesign.LowSpeedBrakeRiseScale<1
    assert(handoverSpeed_kmh==0,'Low-speed brake rise calibration requires full-speed NMPC.');
    p.lowSpeedBrakeRiseScale = fullSpeedDesign.LowSpeedBrakeRiseScale;
    opt.lowSpeedBrakeRiseScale = p.lowSpeedBrakeRiseScale;
    modeDirectory = modeDirectory+"_rise"+string(p.lowSpeedBrakeRiseScale);
end
if ~isnan(fullSpeedDesign.SlipCostWeight)
    weight = fullSpeedDesign.SlipCostWeight;
    assert(handoverSpeed_kmh==0 && isfinite(weight) && weight>=0, ...
        'A custom slip cost requires full-speed NMPC and a finite nonnegative weight.');
    opt.weights.slip = weight;
    modeDirectory = modeDirectory+"_slipw"+string(weight);
end
if fullSpeedDesign.DualStart
    assert(handoverSpeed_kmh==0,'Dual start requires full-speed NMPC.');
    opt.dualStart = true;
    modeDirectory = modeDirectory+"_dualstart";
end
if fullSpeedDesign.CorridorRecovery
    assert(handoverSpeed_kmh==0 && triggeredCorridor && isfield(opt,'selectByClearance'), ...
        'Corridor recovery requires full-speed NMPC with triggered clearance selection.');
    opt.corridorRecovery = struct('preview_s',1.0,'terminal_s',0.4);
    modeDirectory = modeDirectory+"_recovery";
end
if fullSpeedDesign.BrakeYawBalance || fullSpeedDesign.BrakeYawAdaptive
    assert(handoverSpeed_kmh==0,'Brake yaw balance requires full-speed NMPC.');
    assert(~(fullSpeedDesign.BrakeYawBalance && fullSpeedDesign.BrakeYawAdaptive), ...
        'Select either the fixed or adaptive brake yaw limit.');
    turn = sign(road.curvature);
    opt.brakeYawBalance = turn*(road.muLeft-road.muRight)>0;
    if opt.brakeYawBalance, p.brakeYawBalanceSide = turn; end
    if fullSpeedDesign.BrakeYawAdaptive
        opt.brakeYawRelaxation = struct('maxInwardMoment_Nm',900, ...
            'tightClearance_m',0.15,'openClearance_m',0.50, ...
            'yawLookahead_s',0.35,'inwardHeadingLimit_rad',deg2rad(3));
        if opt.brakeYawBalance, p.brakeYawRelaxation = opt.brakeYawRelaxation; end
        modeDirectory = modeDirectory+"_yawadaptive";
    else
        modeDirectory = modeDirectory+"_yawbalance";
    end
end
wheelOptions = [];
if triggeredCorridor
    wheelOptions = rmfield(opt,{'corridorReserve','corridorSlackWeight','corridorTrigger'});
end
if assistMlp
    modeDirectory = "MLP_" + student.id + "_" + mlpExperiment;
end
if guardMlp
    opt.mlpClearanceTrigger = 0.12;
end
caseDir = fullfile(outputRoot,caseId,modeDirectory);
if fullSpeedDesign.EntryCheckOnly, caseDir = fullfile(outputRoot,caseId,'pre_brake'); end
frontGuess = deg2rad(1.42);
[vs,io] = prepareEclassCarSim(caseDir,'F:\CarSim',opt.initialSpeed,road,frontGuess);
cleanup = onCleanup(@()vs.Close());
dt = opt.sampleTime/opt.plantSubsteps;
assert(abs(dt/vs.StepSize - round(dt/vs.StepSize)) < 1e-8, 'Co-simulation step must be a multiple of CarSim step.');

[data,simTime,front] = approachCurve(vs,io.fixedMu,opt,road,dt,frontGuess);
anchor = struct('x',data(5),'y',data(6), 'tangent',deg2rad(data(4))+atan2(data(2),data(1)), ...
                'radius',1/road.curvature);
startSpeed = hypot(data(1),data(2));
targetYaw = rad2deg((startSpeed/3.6)*road.curvature);
entryPassed = abs(startSpeed-opt.initialSpeed*3.6)<0.65 && abs(data(3)-targetYaw)<0.65;
if fullSpeedDesign.EntryCheckOnly
    normalLoad = data(23:26);
    result = table(caseId,opt.initialSpeed*3.6,road.muLeft,road.muRight,startSpeed,data(3),targetYaw, ...
        rad2deg(front),sum(io.fixedMu(:).*normalLoad)/sum(normalLoad),entryPassed, ...
        'VariableNames',{'Case','NominalSpeed_kmh','MuLeft','MuRight','InitialSpeed_kmh', ...
        'InitialYaw_degps','TargetYaw_degps','FrontCommand_deg','LoadWeightedMu','EntryPassed'});
    return
end
assert(entryPassed,'EclassCarSim:PreBrakeCondition', ...
    'Pre-brake condition differs from nominal (speed %.3f km/h, yaw %.3f vs %.3f deg/s).',startSpeed,data(3),targetYaw);
fprintf('%s %s: at brake onset %.2f km/h, yaw %.2f deg/s, front request %.3f deg.\n', ...
    caseId,mode,startSpeed,data(3),rad2deg(front));

initialTime = simTime;
maxSamples = round(opt.maxTime/dt) + 1;
run = struct('mode',mode, 't',zeros(1,maxSamples), 'x',zeros(15,maxSamples), ...
    'distance',zeros(1,maxSamples), 'signals',zeros(numel(io.exports),maxSamples), ...
    'requested',zeros(5,maxSamples), 'guard',false(4,maxSamples));
run.HandoverTime_s = NaN;
solverLog = zeros(4,ceil(opt.maxTime/opt.sampleTime));
if useMlp
    inferenceLog = zeros(2,size(solverLog,2));
    inferenceCount = 0;
end
if assistMlp
    supervisorLog = nan(9,size(solverLog,2));
    supervisorCount = 0;
    teacherCorridorActive = false;
    run.MlpFallbackTime_s = NaN;
end
if recordTrigger
    run.CorridorActivationTime_s = NaN;
    corridorLog = nan(3,size(solverLog,2));
    if fullSpeedDesign.CorridorRecovery
        recoveryLog = nan(1,size(solverLog,2));
    end
end
if recordDiagnostics
    diagnosticLog = cell(size(solverLog,2),1);
end
applied = zeros(5,1);
requested = zeros(5,1);
warm = [];
j = 0;
peakSlip = 0;
overSlipTime = 0;
frontPreview = front.*ones(1,sum(opt.blockLengths));
for i = 1:maxSamples
    [state,obs] = feedback(data,anchor,applied,p);
    run.x(:,i) = state;
    run.signals(:,i) = data;
    run.t(i) = simTime - initialTime;
    speed = hypot(state(1),state(2));
    aboveAbs = obs.vxWheel > p.absMinSpeed;
    if any(aboveAbs), peakSlip = max(peakSlip,max(obs.lambda(aboveAbs))); end
    if unassistedCollection && eclassRectClearance(state,road,p)<0, break; end
    if i == maxSamples || speed <= opt.stopSpeed, break; end

    if useHandover && speed <= opt.lowSpeedHandover && isnan(run.HandoverTime_s)
        run.HandoverTime_s = run.t(i);
    end
    predictiveActive = useHandover && isnan(run.HandoverTime_s);
    controlTick = mod(i-1,opt.plantSubsteps)==0;
    if predictiveActive && controlTick && useMlp
        preview = NaN;
        if ~assistMlp || isnan(run.MlpFallbackTime_s)
            clock = tic;
            requested = eclassMlpPredict(student,eclassMlpFeatures(state,front,road));
            inferenceCount = inferenceCount+1;
            inferenceLog(:,inferenceCount) = [i;toc(clock)];
            if guardMlp
                preview = eclassMlpPreviewClearance(student,state,front,requested,road,p,opt);
                if ~isfinite(preview) || preview<=opt.mlpClearanceTrigger
                    run.MlpFallbackTime_s = run.t(i);
                end
            end
        end
        if assistMlp
            fallback = isfinite(run.MlpFallbackTime_s);
            teacher = nan(5,1);
            teacherClearance = NaN;
            if collectMlp || fallback
                baseline = eclassBrakeBaseline(state,front,road,p,true,obs);
                [teacher,warm,~,detail,teacherCorridorActive] = eclassCarSimNmpcRequest( ...
                    state,frontPreview,road,p,opt,wheelOptions,warm,baseline,teacherCorridorActive,collectMlp);
                if collectMlp
                    teacherClearance = detail.prediction.minimumClearance(1);
                end
            end
            if fallback
                requested = teacher;
            end
            supervisorCount = supervisorCount+1;
            supervisorLog(:,supervisorCount) = [i;preview;teacherClearance;double(fallback);teacher];
        end
    elseif predictiveActive && controlTick
        baseline = eclassBrakeBaseline(state,front,road,p,true,obs);
        clock = tic;
        wasActive = triggeredCorridor && isfinite(run.CorridorActivationTime_s);
        previousState = [];
        if fullSpeedDesign.CorridorRecovery && i>2*opt.plantSubsteps
            previousState = run.x(:,i-2*opt.plantSubsteps);
        end
        [requested,warm,status,detail,corridorActive,proposalClearance,riskPreview] = eclassCarSimNmpcRequest( ...
            state,frontPreview,road,p,opt,wheelOptions,warm,baseline,wasActive,recordDiagnostics,previousState);
        if corridorActive && ~wasActive
            run.CorridorActivationTime_s = run.t(i);
        end
        j = j+1;
        solverLog(:,j) = [toc(clock);status.exitFlag;status.iterations;status.accepted];
        if triggeredCorridor
            corridorLog(:,j) = [i;proposalClearance;corridorActive];
            if fullSpeedDesign.CorridorRecovery, recoveryLog(j) = riskPreview; end
        end
        if recordDiagnostics
            detail.sample = i;
            detail.absDyc = baseline;
            detail.abs = eclassBrakeBaseline(state,front,road,p,false,obs);
            if triggeredCorridor
                if ~corridorActive
                    detail.corridor = [];
                end
                detail = orderfields(detail);
            end
            diagnosticLog{j} = detail;
        end
    elseif ~predictiveActive
        requested = eclassBrakeBaseline(state,front,road,p,mode~="ABS",obs);
    end
    run.requested(:,i) = requested;
    run.guard(:,i) = eclassBrakeGuardMask(obs.lambda,obs.vxWheel,p);
    overSlipTime = overSlipTime + dt*any(obs.lambda > p.absGuardSlip & aboveAbs);
    applied = applyLimits(applied,requested,obs,run.guard(:,i),p,dt,state,road);
    [~, lateral] = pathPosition(data(27:30),data(31:34),anchor);
    mu = road.muRight+(road.muLeft-road.muRight).*(1+tanh((lateral-road.seamOffset)/road.seamWidth))/2;
    nextTime = initialTime+i*dt;
    next = advance(vs,nextTime,front,applied,mu,0);
    newSpeed = hypot(next(1),next(2))/3.6;
    if newSpeed < opt.stopSpeed
        % Interpolate all measurements and the actuator memory to the same
        % terminal event. The solver completes the native step as usual.
        fraction = min(1,max(0,(speed-opt.stopSpeed)/(speed-newSpeed)));
        run.t(i+1) = run.t(i)+dt*fraction;
        run.distance(i+1) = run.distance(i)+dt*fraction*(speed+opt.stopSpeed)/2;
        data = data+fraction*(next-data);
        memory = run.x(11:15,i)+fraction*(applied-run.x(11:15,i));
        run.x(:,i+1) = feedback(data,anchor,memory,p);
        run.signals(:,i+1) = data;
        i = i+1;
        break;
    end
    run.distance(i+1) = run.distance(i)+dt*(speed+newSpeed)/2;
    simTime = nextTime;
    data = next;
end
fields = {'t','x','distance','signals','requested','guard'};
for k = 1:numel(fields)
    name = fields{k};
    run.(name) = run.(name)(:,1:i);
end
run.solver = array2table(solverLog(:,1:j).','VariableNames',{'Solve_s','ExitFlag','Iterations','Accepted'});
if useMlp
    run.inference = array2table(inferenceLog(:,1:inferenceCount).','VariableNames',{'Sample','Inference_s'});
    result.studentModelId = student.id;
    result.mlpExperiment = mlpExperiment;
end
if assistMlp
    s = supervisorLog(:,1:supervisorCount).';
    run.mlpSupervisor = table(s(:,1),s(:,2),s(:,3),logical(s(:,4)),s(:,5:9), ...
        'VariableNames',{'Sample','PreviewClearance_m','TeacherClearance_m','TeacherActuated','TeacherCommand'});
end
if recordTrigger
    run.corridorTrigger = table(corridorLog(1,1:j).',corridorLog(2,1:j).',logical(corridorLog(3,1:j).'), ...
        'VariableNames',{'Sample','ProposalClearance_m','Active'});
    if fullSpeedDesign.CorridorRecovery
        run.corridorTrigger.MeasuredPreviewClearance_m = recoveryLog(1:j).';
    end
end
if recordDiagnostics
    run.diagnostics = vertcat(diagnosticLog{1:j});
end
outcome = eclassStopOutcome(run,road,opt,p);
assert(all(isfinite(run.x),'all') && all(diff(run.t)>0),'Incomplete CarSim trajectory.');
beta = atan2(run.x(2,:),max(run.x(1,:),p.slipSpeedFloor));
result.summary = table(caseId,mode,startSpeed,run.signals(3,1),rad2deg(front),outcome.reached,outcome.comparable, ...
    outcome.distance,outcome.distanceAtExit,outcome.timeAtExit,outcome.maxOverhang, ...
    max(abs(run.x(9,:))),max(rad2deg(abs(beta(run.x(1,:)>p.absMinSpeed)))), ...
    peakSlip,overSlipTime,run.HandoverTime_s,run.t(end),run.distance(end), ...
    'VariableNames',{'Case','Mode','InitialSpeed_kmh','InitialYaw_degps','FrontCommand_deg','ReachedStop', ...
    'ComparableStop','ComparableDistance_m','DistanceAtExit_m','TimeAtExit_s','CorridorOver_m', ...
    'MaxAbsEy_m','MaxAbsBeta_deg','PeakSlipAbsActive','TimeSlipAbove040_s','HandoverTime_s','BrakeTime_s','RawDistance_m'});
result.run = run;
result.road = road;
result.options = opt;
result.channels = io.exports;
result.curveOrigin = anchor;
result.nativeStep = vs.StepSize;
pendingResult = tempname(caseDir)+".mat";
save(pendingResult,'result');
movefile(pendingResult,fullfile(caseDir,'eclassCarSimResult.mat'),'f');
disp(result.summary);
end

function [data,t,front] = approachCurve(vs,mu,opt,road,dt,front)
t = vs.StartTime;
data = double(vs.Outputs());
speedIntegral = 0;
frontDegrees = rad2deg(front);
for k = 1:round(3/dt)
    errorSpeed = opt.initialSpeed*3.6 - data(1);
    speedIntegral = min(max(speedIntegral+0.035*dt*errorSpeed,-0.12),0.24);
    throttle = min(max(0.045+0.06*errorSpeed+speedIntegral,0),0.34);
    if k*dt > 0.65 && k*dt <= 2.55
        yawReference = rad2deg(data(1)/3.6*road.curvature);
        frontDegrees = min(max(frontDegrees+dt*0.42*(yawReference-data(3)),0.65),2.60);
    end
    front = deg2rad(frontDegrees);
    t = vs.StartTime+k*dt;
    data = advance(vs,t,front,zeros(5,1),mu,throttle);
end
end

function data = advance(vs,time,front,applied,mu,throttle)
vector = [rad2deg([front;front;applied(1);applied(1)]); -applied(2:5); mu(:);mu(:);throttle];
data = double(vs.Advance(time,NET.convertArray(vector(:).','System.Double')));
data = data(:);
end

function [x, obs] = feedback(data,anchor,applied,p)
[s,ey] = pathPosition(data(5),data(6),anchor);
epsi = deg2rad(data(4))-anchor.tangent-s/anchor.radius;
x = [data(1:2)/3.6;deg2rad(data(3));data(7:10)*(pi/30);s;ey;atan2(sin(epsi),cos(epsi));applied];
if nargout > 1
    steer = deg2rad(data(15:18));
    vxWheel = cos(steer).*(x(1)-p.yWheel*x(3))+sin(steer).*(x(2)+p.xWheel*x(3));
    fyBody = sin(steer).*data(47:50)+cos(steer).*data(51:54);
    obs = struct('vxWheel',vxWheel,'lambda',-data(19:22),'alpha',deg2rad(data(43:46)), ...
        'Fz',data(23:26),'mu',data(35:38),'Fx',data(47:50),'yawLat',sum(p.xWheel.*fyBody));
end
end

function [s,ey] = pathPosition(x,y,anchor)
dx = x-anchor.x; dy = y-anchor.y;
along = cos(anchor.tangent)*dx+sin(anchor.tangent)*dy;
left = -sin(anchor.tangent)*dx+cos(anchor.tangent)*dy;
inner = anchor.radius-left;
s = anchor.radius*atan2(along,inner);
ey = anchor.radius-hypot(along,inner);
end

function apply = applyLimits(last,request,obs,guard,p,dt,state,road)
rearDelta = min(max(request(1)-last(1),-p.rearRate*dt),p.rearRate*dt);
torque = eclassBrakeTorqueStep(last(2:5),request(2:5),obs.Fx,obs.vxWheel,guard,p,dt,state,road);
apply = [min(max(last(1)+rearDelta,-p.rearMax),p.rearMax);torque];
end
