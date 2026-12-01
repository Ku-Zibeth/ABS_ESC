function [road, opt] = eclassSplitMuScenario()
%ECLASSSPLITMUSCENARIO Nominal left-hand turn during emergency braking.
% The split follows the reference road tangent and is evaluated at each tire.
road = struct('curvature', 1/150, 'muLeft', 0.25, 'muRight', 0.85, ...
    'seamOffset', 0, 'seamWidth', 0.08, 'halfWidth', 1.75);

opt.initialSpeed = 60/3.6;
opt.stopSpeed = 1/3.6;
opt.lowSpeedHandover = 12/3.6; % Latch ABS+DYC once vehicle speed falls below this.
opt.maxTime = 12;
opt.sampleTime = 0.05;
opt.plantSubsteps = 10;
opt.predictionSubsteps = 3;
opt.blockLengths = [1, 3, 8];
opt.tailDecel = 4;
opt.distanceScale = opt.initialSpeed^2 / (2*opt.tailDecel);
opt.betaLimit = deg2rad(5);
opt.yawErrorLimit = deg2rad(12);
opt.scales = struct('ey', 0.45, 'course', deg2rad(5), 'beta', deg2rad(3), ...
    'yaw', deg2rad(8), 'slip', 0.10);
opt.weights = struct('distance', 12, 'path', 1.4, 'course', 0.8, 'beta', 0.25, ...
    'yaw', 0.65, 'rear', 0.012, 'stability', 120, 'corridor', 180, ...
    'slip', 12, 'slew', 0.08);
opt.differenceStep = 0.001;
opt.solver = optimoptions('fmincon', 'Algorithm', 'sqp', 'Display', 'off', ...
    'SpecifyObjectiveGradient', true, 'MaxIterations', 12, ...
    'MaxFunctionEvaluations', 160, 'OptimalityTolerance', 3e-3, 'StepTolerance', 1e-5);
end
