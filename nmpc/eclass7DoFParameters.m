function p = eclass7DoFParameters()
%ECLASS7DOFPARAMETERS Parameters and limits for the nominal simulation.
root = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(root, 'tire_mf'));
echo = fileread(fullfile(root, 'EclassCarData.txt'));
data = load(fullfile(root, 'tire_mf', 'eclassTireMFParameters.mat'), 'model');
p.tire = data.model;

p.mass = keyword(echo, 'M_TL');
p.yawInertia = keyword(echo, 'IZZ_TL');
p.cgHeight = keyword(echo, 'H_CG_TL') / 1000;
p.a = (keyword(echo, 'LX_CG_TL') - keyword(echo, 'LX_AXLE(1)')) / 1000;
p.L = (keyword(echo, 'LX_AXLE(2)') - keyword(echo, 'LX_AXLE(1)')) / 1000;
p.b = p.L - p.a;
p.track = [keyword(echo, 'L_TRACK(1)'); keyword(echo, 'L_TRACK(2)')] / 1000;
p.xWheel = [p.a; p.a; -p.b; -p.b];
p.yWheel = [p.track(1); -p.track(1); p.track(2); -p.track(2)] / 2;
wheel = {'(1,1)', '(1,2)', '(2,1)', '(2,2)'};
p.radius = cellfun(@(i) keyword(echo, ['RRE', i]), wheel(:)) / 1000;
p.wheelInertia = cellfun(@(i) keyword(echo, ['ISPIN', i]), wheel(:));
p.gravity = 9.80665;
p.staticLoad = p.mass * p.gravity * [p.b; p.b; p.a; p.a] / (2*p.L);
p.rollFront = p.b / p.L; % Approximate front share of lateral load transfer.
p.bodyWidth = keyword(echo, 'WID_SM') / 1000;
p.bodyHalfLength = 2.45; % Assumed body envelope about the CG, in metres.
p.slipSpeedFloor = 0.5;
p.absMinSpeed = keyword(echo, 'ABS_VMIN(1)') / 3.6;

% Nominal research actuator limits. Rear steering is added to the E-Class.
p.rearMax = deg2rad(4);
p.rearRate = deg2rad(65);
p.brakeMax = [2200; 2200; 1700; 1700]; % Nm at the wheels
p.brakeRateUp = 14000; % Nm/s
p.brakeRateDown = 24000;
p.absGuardSlip = 0.40;

% Axis stiffnesses apply only to the nominal linear steering reference.
h = 1e-5;
[~, Fy] = eclassTireMF(0, h, p.staticLoad, 1, p.tire);
p.Cf = -sum(Fy(1:2)) / h;
p.Cr = -sum(Fy(3:4)) / h;
end

function value = keyword(echo, name)
key = regexptranslate('escape', name);
match = regexp(echo, ['(?m)^\s*(?:!\s*)?', key, '\s+([-+\d.eE]+)\s*;'], 'tokens', 'once');
assert(~isempty(match), 'Missing E-Class parameter %s.', name);
value = str2double(match{1});
assert(isfinite(value), 'Invalid E-Class parameter %s.', name);
end
