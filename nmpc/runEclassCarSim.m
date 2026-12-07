function result = runEclassCarSim(caseId, mode, outputRoot, handoverSpeed_kmh, recordDiagnostics, predictionSubsteps, predictionVariant, handoverClearance_m, corridorReserve_m, corridorTrigger_m, experiment, studentModelFile, mlpExperiment)
%RUNECLASSCARSIM Compare the five-input NMPC with baselines on CarSim 2024.1.
% Call once per MATLAB process. The output contains the generated .sim/.par,
% native solver results, controller requests, measured forces, and stop outcome.
% An explicit handover speed runs an NMPC ablation in a separate directory.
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
% "collect" also queries the expert on the states reached before fallback.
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
    mlpExperiment (1,1) string {mustBeMember(mlpExperiment,["plain","collect","guarded"])} = "plain"
end
assert(ismember(mode,["ABS","ABS+DYC","NMPC","NMPC 2WS","MLP"]),'Unknown controller mode.');
useNmpc = ismember(mode,["NMPC","NMPC 2WS"]);
useMlp = mode == "MLP";
useHandover = useNmpc || useMlp;
assistMlp = mlpExperiment~="plain";
collectMlp = mlpExperiment=="collect";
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
        handoverSpeed_kmh >= p.absMinSpeed*3.6-1e-8 && handoverSpeed_kmh < opt.initialSpeed*3.6, ...
        'Select an NMPC handover speed between the ABS cutoff and the initial speed.');
    opt.lowSpeedHandover = handoverSpeed_kmh/3.6;
    modeDirectory = modeDirectory + "_handover_" + string(handoverSpeed_kmh);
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
if triggeredCorridor
    opt.corridorTrigger = 0.08;
    if ~isnan(corridorTrigger_m)
        assert(isfinite(corridorTrigger_m) && corridorTrigger_m>=0,'Set a nonnegative corridor trigger.');
        opt.corridorTrigger = corridorTrigger_m;
        modeDirectory = modeDirectory + "_trigger" + string(corridorTrigger_m);
    end
    wheelOptions = rmfield(opt,{'corridorReserve','corridorSlackWeight','corridorTrigger'});
else
    assert(isnan(corridorTrigger_m),'Select wheel_corridor_triggered to set a corridor trigger.');
    wheelOptions = [];
end
if assistMlp
    opt.mlpClearanceTrigger = 0.12;
    modeDirectory = "MLP_" + student.id + "_" + mlpExperiment;
end
caseDir = fullfile(outputRoot,caseId,modeDirectory);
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
assert(abs(startSpeed-opt.initialSpeed*3.6)<0.65 && abs(data(3)-targetYaw)<0.65,'EclassCarSim:PreBrakeCondition', ...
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
            if assistMlp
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
        [requested,warm,status,detail,corridorActive,proposalClearance] = eclassCarSimNmpcRequest( ...
            state,frontPreview,road,p,opt,wheelOptions,warm,baseline,wasActive,recordDiagnostics);
        if corridorActive && ~wasActive
            run.CorridorActivationTime_s = run.t(i);
        end
        j = j+1;
        solverLog(:,j) = [toc(clock);status.exitFlag;status.iterations;status.accepted];
        if triggeredCorridor
            corridorLog(:,j) = [i;proposalClearance;corridorActive];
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
    run.guard(:,i) = obs.lambda > p.absGuardSlip & aboveAbs;
    overSlipTime = overSlipTime + dt*any(run.guard(:,i));
    applied = applyLimits(applied,requested,obs,run.guard(:,i),p,dt);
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

function apply = applyLimits(last,request,obs,guard,p,dt)
rearDelta = min(max(request(1)-last(1),-p.rearRate*dt),p.rearRate*dt);
goal = min(max(request(2:5),0),p.brakeMax);
guardTorque = max(0,-0.7.*p.radius.*obs.Fx);
goal(guard) = min(goal(guard),guardTorque(guard));
torqueDelta = min(max(goal-last(2:5),-p.brakeRateDown*dt),p.brakeRateUp*dt);
apply = [min(max(last(1)+rearDelta,-p.rearMax),p.rearMax);last(2:5)+torqueDelta];
end
