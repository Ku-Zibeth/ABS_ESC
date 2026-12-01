function result = runEclassCarSim(caseId, mode, outputRoot)
%RUNECLASSCARSIM Compare the five-input NMPC with baselines on CarSim 2024.1.
% Call once per MATLAB process. The output contains the generated .sim/.par,
% native solver results, controller requests, measured forces, and stop outcome.
arguments
    caseId (1,1) string
    mode (1,1) string
    outputRoot (1,1) string = fullfile(fileparts(mfilename('fullpath')), 'results', 'carsim_validation')
end
assert(ismember(mode,["ABS","ABS+DYC","NMPC"]),'Unknown controller mode.');
[road,opt] = eclassSplitMuScenario();
switch caseId
    case "strong_split"
        road.muLeft = 0.20; road.muRight = 1.00;
    case "uniform_high"
        road.muLeft = 0.85; road.muRight = 0.85;
    case "near_uniform_left_low"
        road.muLeft = 0.80; road.muRight = 0.90;
    case "near_uniform_right_low"
        road.muLeft = 0.90; road.muRight = 0.80;
    otherwise
        error('Unknown CarSim test case: %s.',caseId);
end
p = eclass7DoFParameters();
caseDir = fullfile(outputRoot,caseId,replace(mode,'+','_'));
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
assert(abs(startSpeed-opt.initialSpeed*3.6)<0.65 && abs(data(3)-targetYaw)<0.65, ...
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

    if mode == "NMPC" && speed <= opt.lowSpeedHandover && isnan(run.HandoverTime_s)
        run.HandoverTime_s = run.t(i);
    end
    nmpcActive = mode == "NMPC" && isnan(run.HandoverTime_s);
    if nmpcActive && mod(i-1,opt.plantSubsteps)==0
        baseline = eclassBrakeBaseline(state,front,road,p,true,obs);
        clock = tic;
        [requested,warm,status] = eclassNmpcMove(state,frontPreview,road,p,opt,warm,baseline);
        j = j+1;
        solverLog(:,j) = [toc(clock);status.exitFlag;status.iterations;status.accepted];
    elseif ~nmpcActive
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
save(fullfile(caseDir,'eclassCarSimResult.mat'),'result');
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
