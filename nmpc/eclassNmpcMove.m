function [command, nextWarm, report] = eclassNmpcMove(state, frontPreview, road, p, opt, warm, baseline)
%ECLASSNMPCMOVE Rear-steer and four brake torque requests from a shooting NMPC.
% Bounds are on normalized requests. Applied angle and torques obey actuator
% rate and slip-release limits inside the rollout and in the closed loop.

active = 1:5;
if isfield(opt, 'rearSteering') && ~opt.rearSteering
    active = 2:5;
end
nCommand = numel(active);
allScale = [p.rearMax; p.brakeMax];
scale = allScale(active);
block = repelem(1:numel(opt.blockLengths), opt.blockLengths);
first = [1, 1+cumsum(opt.blockLengths(1:end-1))];
fallback = repmat(baseline(active) ./ scale, numel(first), 1);
allLower = [-1; 0; 0; 0; 0];
lower = repmat(allLower(active), numel(first), 1);
upper = ones(size(lower));
if isempty(warm)
    warm = fallback;
end
warm = min(max(warm, lower), upper);
fallback = min(max(fallback, lower), upper);
seedCost = rollout([warm, fallback]);
[bestCost, seed] = min(seedCost);
start = warm;
if seed == 2
    start = fallback;
end
best = start;

[q, cost, flag, info] = fmincon(@objective, start, [], [], [], [], lower, upper, [], opt.solver);
accepted = all(isfinite(q)) && isfinite(cost) && cost <= bestCost + 1e-8 && ...
    all(q >= lower-1e-7 & q <= upper+1e-7);
if accepted
    best = min(max(q, lower), upper);
    bestCost = cost;
end
sequence = reshape(best, nCommand, []);
command = zeros(5, 1);
command(active) = sequence(:, 1) .* scale;
shift = block(min(first+1, numel(block)));
nextWarm = reshape(sequence(:, shift), [], 1);
report = struct('exitFlag', flag, 'iterations', info.iterations, 'accepted', accepted, ...
    'cost', bestCost, 'baselineCost', seedCost(2));

    function [value, gradient] = objective(q)
        if nargout < 2
            value = rollout(q);
            return
        end
        h = opt.differenceStep .* ones(size(q));
        h(q + h > upper) = -opt.differenceStep;
        batch = [q, q + diag(h)];
        values = rollout(batch);
        value = values(1);
        gradient = (values(2:end).' - value) ./ h;
    end

    function cost = rollout(q)
        n = size(q, 2);
        x = repmat(state, 1, n);
        cost = zeros(1, n);
        distance = cost;
        dt = opt.sampleTime / opt.predictionSubsteps;
        nSteps = numel(block);
        prev = state(10+active) ./ scale;

        for j = 1:nSteps
            ix = (block(j)-1)*nCommand + (1:nCommand);
            req = zeros(5, n);
            req(active, :) = q(ix, :) .* scale;
            oldSpeed = hypot(x(1, :), x(2, :));
            for k = 1:opt.predictionSubsteps
                [x, obs] = eclass7DoFStep(x, req, frontPreview(j), road, p, dt);
                cost = cost + stateCost(x, obs, frontPreview(j)) / (nSteps*opt.predictionSubsteps);
            end
            newSpeed = hypot(x(1, :), x(2, :));
            distance = distance + opt.sampleTime .* (oldSpeed + newSpeed)/2;
            applied = x(10+active, :) ./ scale;
            cost = cost + opt.weights.slew .* sum((applied-prev).^2, 1) / nSteps;
            prev = applied;
        end
        tail = max(hypot(x(1, :), x(2, :)).^2-opt.stopSpeed^2, 0) / (2*opt.tailDecel);
        cost = cost + opt.weights.distance .* (distance + tail) / opt.distanceScale;
    end

    function cost = stateCost(x, obs, front)
        vx = x(1, :);
        beta = atan2(x(2, :), max(vx, p.slipSpeedFloor));
        % Reduce sideslip weighting as the ABS low-speed threshold is reached.
        lowSpeedWeight = min(vx / p.absMinSpeed, 1);
        course = x(10, :) + beta;
        eR = x(3, :) - vx .* road.curvature;
        bodyEdge = eclassCorridorEdge(x, p);
        betaOver = max(abs(beta) - opt.betaLimit, 0) / opt.betaLimit .* lowSpeedWeight;
        yawOver = max(abs(eR) - opt.yawErrorLimit, 0) / opt.yawErrorLimit;
        roadOver = max(bodyEdge - road.halfWidth, 0) / opt.scales.ey;
        slipCeiling = min(0.35, max(0.11, 0.25 .* obs.mu + 1.2 .* abs(obs.alpha)));
        slipOver = max(obs.lambda - slipCeiling, 0) .* (obs.vxWheel > p.absMinSpeed);
        rearRatio = (-p.b + p.mass*p.a/(p.L*p.Cr).*vx.^2) ./ ...
            (p.a + p.mass*p.b/(p.L*p.Cf).*vx.^2);
        rearRef = min(max(rearRatio .* front, -p.rearMax), p.rearMax);
        w = opt.weights;
        s = opt.scales;
        cost = w.path .* (x(9, :)/s.ey).^2 + w.course .* (course/s.course).^2 .* lowSpeedWeight + ...
            w.beta .* (beta/s.beta).^2 .* lowSpeedWeight + w.yaw .* (eR/s.yaw).^2 + ...
            (nCommand == 5) .* w.rear .* ((x(11, :)-rearRef)/p.rearMax).^2 + ...
            w.stability .* (betaOver.^2 + yawOver.^2) + w.corridor .* roadOver.^2 + ...
            w.slip .* sum((slipOver/s.slip).^2, 1);
    end
end
