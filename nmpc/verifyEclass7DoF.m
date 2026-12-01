function checks = verifyEclass7DoF(p)
%VERIFYECLASS7DOF Check force balance and the signs of steering and split yaw.
if nargin == 0
    p = eclass7DoFParameters();
end
[road, ~] = eclassSplitMuScenario();
road.curvature = 0;
x = zeros(15, 1);
x(1) = 60/3.6;
x(4:7) = x(1) ./ p.radius;
zero = zeros(5, 1);
[xFree, free] = eclass7DoFStep(x, zero, 0, road, p, 0.005);
assert(norm(xFree(1:7)-x(1:7), inf) < 1e-10, 'Free rolling changed the body or wheel speeds.');
assert(norm(free.Fz-p.staticLoad, inf) < 1e-8, 'Static wheel loads changed.');

uniform = road;
uniform.muLeft = uniform.muRight;
brake = [0; 1100; 1100; 850; 850];
xBrake = advance(x, brake, 0, uniform, p, 0.005);
[~, info] = eclass7DoFStep(xBrake, brake, 0, uniform, p, 0);
assert(xBrake(1) < x(1) && abs(xBrake(3)) < 1e-10, 'Symmetric braking test failed.');
assert(sum(info.Fz(1:2)) > sum(p.staticLoad(1:2)), 'Braking did not transfer load forward.');
assert(abs(sum(info.Fz)-p.mass*p.gravity) < 1e-8, 'Vertical load is not conserved.');

xSplit = advance(x, brake, 0, road, p, 0.005);
mirror = road;
mirror.muLeft = road.muRight;
mirror.muRight = road.muLeft;
xMirror = advance(x, brake, 0, mirror, p, 0.005);
assert(xSplit(3) < -0.01 && abs(xSplit(3)+xMirror(3)) < 1e-9, 'Split friction yaw did not reverse.');

front = deg2rad(2);
xTurn = advance(x, zero, front, uniform, p, 0.005);
[~, turn] = eclass7DoFStep(xTurn, zero, front, uniform, p, 0);
assert(xTurn(3) > 0 && turn.Fz(2) > turn.Fz(1) && turn.Fz(4) > turn.Fz(3), ...
    'Left steering did not produce left yaw and outer wheel loading.');
xFine = advance(x, brake, 0, road, p, 0.0025);
assert(abs(xFine(1)-xSplit(1)) < 0.15 && abs(xFine(3)-xSplit(3)) < 0.035, ...
    'Halving the integration step changed the open-loop result excessively.');
checks = struct('staticLoad_N', free.Fz, 'uniformBrakeAx_mps2', info.ax, ...
    'splitYaw_degps', rad2deg(xSplit(3)), 'mirroredYaw_degps', rad2deg(xMirror(3)), ...
    'turnYaw_degps', rad2deg(xTurn(3)), 'stepSpeedDifference_mps', abs(xFine(1)-xSplit(1)), ...
    'stepYawDifference_degps', rad2deg(abs(xFine(3)-xSplit(3))));
end

function x = advance(x, command, front, road, p, dt)
for k = 1:round(0.35/dt)
    x = eclass7DoFStep(x, command, front, road, p, dt);
end
end
