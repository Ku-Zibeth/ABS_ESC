function command = eclassBrakeBaseline(state, front, road, p, useDyc, feedback)
%ECLASSBRAKEBASELINE Slip-regulated braking with optional differential release.
command = [0; state(12:15)];
if nargin < 6
    [~, feedback] = eclass7DoFStep(state, command, front, road, p, 0);
end
out = feedback;
target = 0.16 .* out.mu;
[FxTarget, ~] = eclassTireMF(target, out.alpha, out.Fz, out.mu, p.tire);
torque = -p.radius .* FxTarget + 6200 .* (target - out.lambda);
lowSpeed = out.vxWheel <= p.absMinSpeed;
torque(lowSpeed) = -p.radius(lowSpeed) .* FxTarget(lowSpeed);
torque = min(max(torque, 0), p.brakeMax);

if useDyc && state(1) > p.absMinSpeed
    % First-order yaw reference. The differential brake request is one
    % side's release so the per-wheel ABS requests remain upper limits.
    rRef = state(1) * road.curvature;
    beta = atan2(state(2), max(state(1), p.slipSpeedFloor));
    desired = p.yawInertia * (4*(rRef-state(3)) + 2*beta);
    expected = out.yawLat + sum(p.yWheel .* torque ./ p.radius);
    correction = desired - expected;
    release = correction .* p.yWheel < 0;
    available = sum(abs(p.yWheel(release)) .* torque(release) ./ p.radius(release));
    if available > 0
        torque(release) = torque(release) .* (1 - min(abs(correction)/available, 1));
    end
end
command(2:5) = torque;
end
