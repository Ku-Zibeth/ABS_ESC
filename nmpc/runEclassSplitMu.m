function result = runEclassSplitMu(road, opt, modes, outputDir)
%RUNECLASSSPLITMU Compare ABS, ABS+DYC and rear-steer NMPC on a split-mu curve.
% Run from the repository with addpath('nmpc'); result=runEclassSplitMu();
% Use [] for the default road/options and a string array to choose modes.
% "NMPC 2WS" fixes the rear wheels at zero while retaining brake optimization.
% Pass an output directory to save the comparison data and PNG.

if nargin < 2 || isempty(road) || isempty(opt)
    [defaultRoad, defaultOpt] = eclassSplitMuScenario();
    if nargin < 1 || isempty(road), road = defaultRoad; end
    if nargin < 2 || isempty(opt), opt = defaultOpt; end
end
if nargin < 3 || isempty(modes)
    modes = ["ABS", "ABS+DYC", "NMPC"];
end
if nargin < 4
    outputDir = '';
end
assert(all(ismember(modes, ["ABS", "ABS+DYC", "NMPC", "NMPC 2WS"])), 'Unknown controller mode.');
assert(road.seamWidth > 0 && all([road.muLeft,road.muRight] >= 0.2 & [road.muLeft,road.muRight] <= 1), ...
    'Select road coefficients in the calibrated range [0.2, 1].');
p = eclass7DoFParameters();
result.checks = verifyEclass7DoF(p);
[initial, front] = initialCorneringState(road, opt, p);
fprintf('Initial speed %.1f km/h, front road wheel angle %.3f deg, curvature %.5f 1/m.\n', ...
    opt.initialSpeed*3.6, rad2deg(front), road.curvature);
runs = cell(numel(modes), 1);
rows = cell(numel(modes), 1);
for i = 1:numel(modes)
    fprintf('Running %s.\n', modes(i));
    runOpt = opt;
    runOpt.rearSteering = modes(i) ~= "NMPC 2WS";
    runs{i} = simulate(initial, front, road, runOpt, p, modes(i));
    rows{i} = measure(runs{i}, road, opt, p);
    if rows{i}.ComparableStop
        fprintf('%s valid stop distance %.2f m.\n', modes(i), rows{i}.ComparableDistance_m);
    elseif isfinite(rows{i}.DistanceAtExit_m)
        fprintf('%s invalid stop: body left corridor at %.2f m.\n', modes(i), rows{i}.DistanceAtExit_m);
    else
        fprintf('%s invalid stop: stop-speed criterion was not reached.\n', modes(i));
    end
end
result.runs = [runs{:}];
result.summary = vertcat(rows{:});
result.road = road;
result.options = opt;
result.frontSteer = front;
disp(result.summary);
if strlength(outputDir) > 0
    if ~isfolder(outputDir)
        mkdir(outputDir);
    end
    save(fullfile(outputDir, 'eclassSplitMuResults.mat'), 'result');
    plotComparison(result, fullfile(outputDir, 'eclassSplitMuComparison.png'));
end
end

function [x, front] = initialCorneringState(road, opt, p)
speed = opt.initialSpeed;
r = speed * road.curvature;
x = zeros(15, 1);
initial = [p.b*road.curvature; p.L*road.curvature];
options = optimoptions('fsolve', 'Display', 'off', 'FunctionTolerance', 1e-10);
[z, residual] = fsolve(@equilibrium, initial, options);
assert(norm(residual, inf) < 1e-5, 'Unable to find the initial cornering equilibrium.');
[~, x] = equilibrium(z);
front = z(2);

    function [residual, value] = equilibrium(z)
        beta = z(1);
        value = x;
        value(1:3) = [speed*cos(beta); speed*sin(beta); r];
        value(10) = -beta;
        steer = [z(2); z(2); 0; 0];
        vx = value(1)-p.yWheel*r;
        vy = value(2)+p.xWheel*r;
        value(4:7) = (vx.*cos(steer)+vy.*sin(steer))./p.radius;
        [~, o] = eclass7DoFStep(value, zeros(5, 1), z(2), road, p, 0);
        residual = [(o.ay-r*value(1))/p.gravity; (o.yawLong+o.yawLat)/(p.mass*p.gravity*p.L)];
    end
end

function run = simulate(x, front, road, opt, p, mode)
dt = opt.sampleTime / opt.plantSubsteps;
maxSamples = ceil(opt.maxTime/dt)+1;
run = struct('mode', mode, 't', zeros(1,maxSamples), 'x', zeros(15,maxSamples), ...
    'distance', zeros(1,maxSamples), 'lambda', zeros(4,maxSamples), 'alpha', zeros(4,maxSamples), ...
    'mu', zeros(4,maxSamples), 'loads', zeros(4,maxSamples), 'absGuard', false(4,maxSamples));
solve = zeros(4, ceil(opt.maxTime/opt.sampleTime));
i = 1;
j = 0;
warm = [];
request = zeros(5, 1);
frontPreview = front .* ones(1, sum(opt.blockLengths));
useNmpc = startsWith(mode, "NMPC");
handoverSpeed = p.absMinSpeed;
if isfield(opt, 'lowSpeedHandover')
    handoverSpeed = opt.lowSpeedHandover;
end
run.HandoverTime_s = NaN;
run.HandoverSpeed_kmh = NaN;
while i < maxSamples && hypot(x(1), x(2)) > opt.stopSpeed
    speed = hypot(x(1), x(2));
    if useNmpc && ~isfinite(run.HandoverTime_s) && speed <= handoverSpeed
        run.HandoverTime_s = run.t(i);
        run.HandoverSpeed_kmh = speed*3.6;
    end
    useBaseline = ~useNmpc || isfinite(run.HandoverTime_s);
    if ~useBaseline && mod(i-1, opt.plantSubsteps) == 0
        baseline = eclassBrakeBaseline(x, front, road, p, true);
        clock = tic;
        [request, warm, status] = eclassNmpcMove(x, frontPreview, road, p, opt, warm, baseline);
        j = j+1;
        solve(:,j) = [toc(clock); status.exitFlag; status.iterations; status.accepted];
    elseif useBaseline
        request = eclassBrakeBaseline(x, front, road, p, mode ~= "ABS");
    end
    [next, out] = eclass7DoFStep(x, request, front, road, p, dt);
    run.x(:,i) = x;
    run.lambda(:,i) = out.lambda;
    run.alpha(:,i) = out.alpha;
    run.mu(:,i) = out.mu;
    run.loads(:,i) = out.Fz;
    run.absGuard(:,i) = out.guard;
    nextSpeed = hypot(next(1), next(2));
    fraction = 1;
    if nextSpeed < opt.stopSpeed
        fraction = (speed-opt.stopSpeed)/(speed-nextSpeed);
        next = x + fraction*(next-x);
        nextSpeed = hypot(next(1), next(2));
    end
    run.t(i+1) = run.t(i) + dt*fraction;
    run.distance(i+1) = run.distance(i) + (speed+nextSpeed)/2*dt*fraction;
    i = i+1;
    x = next;
    if fraction < 1
        break
    end
end
[~, out] = eclass7DoFStep(x, request, front, road, p, 0);
run.x(:,i) = x;
run.lambda(:,i) = out.lambda;
run.alpha(:,i) = out.alpha;
run.mu(:,i) = out.mu;
run.loads(:,i) = out.Fz;
run.absGuard(:,i) = out.guard;
fields = {'t','x','distance','lambda','alpha','mu','loads','absGuard'};
for k = 1:numel(fields)
    name = fields{k};
    data = run.(name);
    run.(name) = data(:,1:i);
end
run.solver = array2table(solve(:,1:j).', 'VariableNames', {'Solve_s','ExitFlag','Iterations','Accepted'});
end

function summary = measure(run, road, opt, p)
x = run.x;
aboveAbs = x(1,:) > p.absMinSpeed;
beta = atan2(x(2,:), max(x(1,:), p.slipSpeedFloor));
eR = x(3,:) - x(1,:)*road.curvature;
stop = eclassStopOutcome(run, road, opt, p);
summary = table(run.mode, stop.reached, run.t(end), run.distance(end), ...
    stop.comparable, stop.distance, stop.timeAtExit, stop.distanceAtExit, run.HandoverTime_s, run.HandoverSpeed_kmh, ...
    max(abs(x(9,:))), max(rad2deg(abs(beta(:,aboveAbs))), [], 'all'), ...
    max(abs(rad2deg(eR))), stop.maxOverhang, max(run.lambda(:,aboveAbs), [], 'all'), ...
    nnz(abs(run.alpha(:,aboveAbs))>pi/12 | run.loads(:,aboveAbs)>10000), ...
    median(run.solver.Solve_s), nnz(run.solver.Accepted), nnz(run.solver.ExitFlag>0), ...
    'VariableNames', {'Mode','ReachedStop','BrakeTime_s','Distance_m','ComparableStop', ...
    'ComparableDistance_m','FirstExitTime_s','DistanceAtExit_m','HandoverTime_s','HandoverSpeed_kmh','MaxAbsEy_m', ...
    'MaxAbsBeta_deg','MaxYawError_degps','CorridorOver_m','MaxLambda', 'TireDomainViolations', ...
    'MedianSolveTime_s','AcceptedMoves','ConvergedMoves'});
end

function plotComparison(result, filename)
fig = figure('Visible','off','Color','white','Position',[80,80,1050,770], 'PaperPositionMode','auto');
cleanup = onCleanup(@() close(fig));
layout = tiledlayout(fig,3,2,'TileSpacing','compact','Padding','loose');
title(layout,sprintf('E-Class split-friction braking on a %.0f m curve',1/abs(result.road.curvature)));
names = {'Speed (km/h)','Distance before stop or exit (m)','Lateral error (m)', ...
    'Yaw-rate error (deg/s)','CG sideslip (deg)','Rear steering (deg)'};
axesList = gobjects(6,1);
for j = 1:6
    ax = nexttile(layout);
    axesList(j) = ax;
    hold(ax,'on'); grid(ax,'on'); ylabel(ax,names{j});
    if j >= 5, xlabel(ax,'Time after brake request (s)'); end
end
colors = [0.38 0.44 0.56; 0.10 0.43 0.68; 0.81 0.31 0.12; 0.25 0.56 0.40];
modeNames = ["ABS", "ABS+DYC", "NMPC", "NMPC 2WS"];
for j = 1:numel(result.runs)
    run = result.runs(j);
    x = run.x;
    history = [hypot(x(1,:),x(2,:))*3.6; run.distance; x(9,:); ...
        rad2deg(x(3,:)-x(1,:)*result.road.curvature); ...
        rad2deg(atan2(x(2,:),max(x(1,:),0.5))); rad2deg(x(11,:))];
    color = colors(modeNames==run.mode,:);
    for k = 1:6
        if k == 2 && isfinite(result.summary.FirstExitTime_s(j))
            tExit = result.summary.FirstExitTime_s(j);
            before = run.t < tExit;
            plot(axesList(k),[run.t(before), tExit], ...
                [run.distance(before), result.summary.DistanceAtExit_m(j)],'LineWidth',1.4,'Color',color);
            plot(axesList(k),tExit,result.summary.DistanceAtExit_m(j),'x','Color',color,'LineWidth',1.6);
        else
            plot(axesList(k),run.t,history(k,:),'LineWidth',1.4,'Color',color,'DisplayName',run.mode);
        end
    end
end
legend(axesList(1),'Location','northeast','Box','off');
print(fig,filename,'-dpng','-r160');
end
