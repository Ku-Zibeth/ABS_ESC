function command = eclassBrakeBaseline(state, front, road, p, useDyc, feedback, useSlipFeedback, yawReference)
%ECLASSBRAKEBASELINE Slip-regulated braking with optional differential release.
% Columns are independent states, as in the NMPC rollout.
% Set useSlipFeedback=false to return the force-based torque for an NMPC seed.
command = [zeros(1,size(state,2)); state(12:15,:)];
if nargin < 6 || isempty(feedback)
    [~, feedback] = eclass7DoFStep(state, command, front, road, p, 0);
end
out = feedback;
target = 0.16 .* out.mu;
[FxTarget, ~] = eclassTireMF(target, out.alpha, out.Fz, out.mu, p.tire);
targetTorque = -p.radius .* FxTarget;
torque = targetTorque;
if nargin < 7 || useSlipFeedback
    torque = targetTorque + 6200 .* (target - out.lambda);
    lowSpeed = out.vxWheel <= p.absMinSpeed;
    torque(lowSpeed) = targetTorque(lowSpeed);
end
torque = min(max(torque, 0), p.brakeMax);

if useDyc
    % First-order yaw reference. The differential brake request is one
    % side's release so the per-wheel ABS requests remain upper limits.
    vx = state(1,:);
    if nargin < 8, yawReference = vx*road.curvature; end
    beta = atan2(state(2,:), max(vx, p.slipSpeedFloor));
    desired = p.yawInertia * (4*(yawReference-state(3,:)) + 2*beta);
    expected = out.yawLat + sum(p.yWheel .* torque ./ p.radius,1);
    correction = desired - expected;
    release = correction .* p.yWheel < 0 & vx > p.absMinSpeed;
    available = sum(abs(p.yWheel) .* (torque.*release) ./ p.radius,1);
    fraction = zeros(size(available));
    canRelease = available > 0;
    fraction(canRelease) = min(abs(correction(canRelease))./available(canRelease),1);
    torque = torque .* (1 - fraction.*release);
end
command(2:5,:) = torque;
end
