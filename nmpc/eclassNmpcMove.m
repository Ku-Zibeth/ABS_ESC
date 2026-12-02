function [command, nextWarm, report, diagnostic] = eclassNmpcMove(state, frontPreview, road, p, opt, warm, baseline)
%ECLASSNMPCMOVE Rear-steer and four brake torque requests from a shooting NMPC.
% Bounds are on normalized requests. Applied angle and torques obey actuator
% rate and slip-release limits inside the rollout and in the closed loop.
% opt.corridorReserve adds a common nonnegative slack, scaled by opt.scales.ey,
% to the body-clearance inequality at every prediction integration node.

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
wheelTolerance = [];
if isfield(opt,'wheelResidualTolerance')
    wheelTolerance = opt.wheelResidualTolerance;
end
forecastHandover = isfield(opt,'handoverClearance');
constrainCorridor = isfield(opt,'corridorReserve');
repairSlack = constrainCorridor && isfield(opt,'repairCorridorSlack') && opt.repairCorridorSlack;
selectByClearance = constrainCorridor && isfield(opt,'selectByClearance') && opt.selectByClearance;
if constrainCorridor
    [seedCost, seedClearance] = rollout([warm, fallback]);
    seedSlack = requiredSlack(seedClearance);
    seedCost = seedCost + opt.corridorSlackWeight .* seedSlack;
    modelCache = struct('q',[],'costGradient',[]);
else
    seedCost = rollout([warm, fallback]);
end
[bestCost, seed] = min(seedCost);
start = warm;
if seed == 2
    start = fallback;
end
best = start;
planNames = ["warm","constant","feedback","sqp"];
selected = seed;
candidateRepair = 0;
bestFallback = seed;

if constrainCorridor
    selectedSlack = seedSlack(seed);
    solver = opt.solver;
    solver.SpecifyConstraintGradient = true;
    [z, cost, flag, info] = fmincon(@corridorObjective,[start;selectedSlack], ...
        [],[],[],[],[lower;0],[upper;Inf],@corridorInequality,solver);
    q = z(1:end-1);
    solverSlack = z(end);
    candidateFeasible = false;
    solverViolation = NaN;
    if all(isfinite(z)) && all(q>=lower-1e-7 & q<=upper+1e-7)
        % Check the trajectory of the clipped command that can be applied.
        evaluateCorridorModel(min(max(q,lower),upper),false);
        minimumSlack = requiredSlack(modelCache.clearance);
        solverViolation = minimumSlack-solverSlack;
        tolerance = opt.solver.ConstraintTolerance;
        candidateSlack = max(minimumSlack,solverSlack);
        if repairSlack
            candidateSlack = minimumSlack;
            candidateRepair = max(0,solverViolation);
        end
        cost = modelCache.cost + opt.corridorSlackWeight*candidateSlack;
        candidateFeasible = all(isfinite(modelCache.clearance)) && isfinite(cost) && ...
            (repairSlack || solverViolation<=tolerance);
    end
else
    [q, cost, flag, info] = fmincon(@objective, start, [], [], [], [], lower, upper, [], opt.solver);
    candidateFeasible = true;
end
accepted = all(isfinite(q)) && isfinite(cost) && cost <= bestCost + 1e-8 && ...
    all(q >= lower-1e-7 & q <= upper+1e-7) && candidateFeasible;
if selectByClearance
    [feedbackCost,feedbackClearance] = rollout(fallback,true,true);
    fallbackSlack = [seedSlack,requiredSlack(feedbackClearance)];
    fallbackCost = [seedCost,feedbackCost + opt.corridorSlackWeight*fallbackSlack(3)];
    % Prefer the least reserve shortfall. Compare costs within the physical
    % equivalent of the constraint tolerance, including when all plans fit.
    tolerance = opt.solver.ConstraintTolerance;
    eligible = fallbackSlack <= min(fallbackSlack)+tolerance;
    fallbackCost(~eligible) = Inf;
    [bestCost,bestFallback] = min(fallbackCost);
    selected = bestFallback;
    selectedSlack = fallbackSlack(selected);
    best = fallback;
    if selected == 1
        best = warm;
    end
    accepted = candidateFeasible && (candidateSlack < selectedSlack-tolerance || ...
        (candidateSlack <= selectedSlack+tolerance && cost <= bestCost+1e-8));
end
if accepted
    best = min(max(q, lower), upper);
    bestCost = cost;
    selected = 4;
    if constrainCorridor
        selectedSlack = candidateSlack;
    end
end
sequence = reshape(best, nCommand, []);
command = zeros(5, 1);
command(active) = sequence(:, 1) .* scale;
shift = block(min(first+1, numel(block)));
nextWarm = reshape(sequence(:, shift), [], 1);
report = struct('exitFlag', flag, 'iterations', info.iterations, 'accepted', accepted, ...
    'cost', bestCost, 'baselineCost', seedCost(2));
if nargout > 3
    % Re-evaluate the applied plan and the constant ABS+DYC reference.
    [costs, clearance, parts, prediction] = rollout([best, fallback],[selected==3,false],true);
    if constrainCorridor
        penalty = opt.corridorSlackWeight .* [selectedSlack,seedSlack(2)];
        costs = costs+penalty;
        parts(7,:) = parts(7,:)+penalty;
    end
    diagnostic = struct('cost', costs, 'parts', parts, 'prediction', prediction, ...
        'warm', warm, 'seed', seed, 'warmCost', seedCost(1), 'sequence', sequence);
    if constrainCorridor
        diagnostic.corridor = struct('clearance_m',clearance,'reserve_m',opt.corridorReserve, ...
            'selectedSlack_m',selectedSlack*opt.scales.ey,'fallbackSlack_m',seedSlack(2)*opt.scales.ey, ...
            'solverSlack_m',solverSlack*opt.scales.ey,'solverViolation_m',solverViolation*opt.scales.ey, ...
            'slackCost',penalty);
        if repairSlack || selectByClearance
            diagnostic.corridor.candidateRepair_m = candidateRepair*opt.scales.ey;
            diagnostic.corridor.selectedPlan = planNames(selected);
            diagnostic.corridor.bestFallbackPlan = planNames(bestFallback);
        end
    end
    if isfield(opt, 'compareFeedbackBaseline') && opt.compareFeedbackBaseline
        [feedbackCost, feedbackClearance, feedbackParts, feedbackPrediction] = ...
            rollout(fallback,true,selectByClearance);
        if constrainCorridor
            feedbackPenalty = opt.corridorSlackWeight*requiredSlack(feedbackClearance);
            feedbackCost = feedbackCost+feedbackPenalty;
            feedbackParts(7) = feedbackParts(7)+feedbackPenalty;
        end
        diagnostic.feedbackBaseline = struct('cost', feedbackCost, 'parts', feedbackParts, ...
            'prediction', feedbackPrediction);
    end
end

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

    function slack = requiredSlack(clearance)
        slack = max(0,max(opt.corridorReserve-clearance,[],1)./opt.scales.ey);
    end

    function [value, gradient] = corridorObjective(z)
        evaluateCorridorModel(z(1:end-1),nargout>1);
        value = modelCache.cost + opt.corridorSlackWeight*z(end);
        if nargout>1
            gradient = [modelCache.costGradient;opt.corridorSlackWeight];
        end
    end

    function [c, ceq, gradient, gradientEq] = corridorInequality(z)
        evaluateCorridorModel(z(1:end-1),nargout>2);
        c = (opt.corridorReserve-modelCache.clearance)./opt.scales.ey - z(end);
        ceq = [];
        if nargout>2
            gradient = [-modelCache.clearanceGradient.'./opt.scales.ey; -ones(1,numel(c))];
            gradientEq = [];
        end
    end

    function evaluateCorridorModel(q, needGradient)
        % Objective and constraint share the plant rollout and its finite differences.
        % Changing only the common slack does not change the predicted trajectory.
        if isequal(q,modelCache.q) && (~needGradient || ~isempty(modelCache.costGradient))
            return
        end
        modelCache.q = q;
        if needGradient
            h = opt.differenceStep .* ones(size(q));
            h(q+h>upper) = -opt.differenceStep;
            [values, clearances] = rollout([q, q+diag(h)]);
            modelCache.cost = values(1);
            modelCache.clearance = clearances(:,1);
            modelCache.costGradient = (values(2:end).'-values(1))./h;
            modelCache.clearanceGradient = (clearances(:,2:end)-clearances(:,1))./h.';
        else
            [modelCache.cost, modelCache.clearance] = rollout(q);
            modelCache.costGradient = [];
            modelCache.clearanceGradient = [];
        end
    end

    function [cost, clearance, parts, prediction] = rollout(q, feedbackBaseline, holdFirstMove)
        n = size(q, 2);
        x = repmat(state, 1, n);
        cost = zeros(1, n);
        distance = cost;
        dt = opt.sampleTime / opt.predictionSubsteps;
        nSteps = numel(block);
        prev = state(10+active) ./ scale;
        collectClearance = nargout > 1;
        capture = nargout > 2;
        if collectClearance
            clearance = zeros(nSteps*opt.predictionSubsteps,n);
        end
        if nargin < 2
            feedbackBaseline = false(1,n);
        end
        useFeedback = any(feedbackBaseline);
        holdFirstMove = nargin > 2 && holdFirstMove;
        handedOver = false(1,n);
        clearanceReserve = zeros(1,n);
        if forecastHandover
            handedOver = hypot(x(1,:),x(2,:))<=opt.lowSpeedHandover;
        end
        if capture
            parts = zeros(10, n);
            prediction.minimumClearance = inf(1, n);
            prediction.peakSlip = zeros(1, n);
            if ~isempty(wheelTolerance)
                prediction.maxWheelResidual = zeros(1,n);
                prediction.wheelRefinements = zeros(1,n);
            end
            if forecastHandover
                prediction.handoverTime = nan(1,n);
                prediction.handoverTime(handedOver) = 0;
                prediction.minimumClearanceAfterHandover = inf(1,n);
            end
        end

        for j = 1:nSteps
            ix = (block(j)-1)*nCommand + (1:nCommand);
            req = zeros(5, n);
            req(active, :) = q(ix, :) .* scale;
            oldSpeed = hypot(x(1, :), x(2, :));
            for k = 1:opt.predictionSubsteps
                appliedRequest = req;
                updating = handedOver | feedbackBaseline;
                if useFeedback && j == 1 && (k == 1 || holdFirstMove)
                    % The actual first feedback request is held for the NMPC
                    % interval. Handover can interrupt the hold.
                    held = feedbackBaseline & (~handedOver | k == 1);
                    appliedRequest(:,held) = repmat(baseline,1,nnz(held));
                    updating(held) = false;
                end
                if any(updating)
                    appliedRequest(:,updating) = eclassBrakeBaseline( ...
                        x(:,updating),frontPreview(j),road,p,true);
                end
                [x, obs] = eclass7DoFStep(x, appliedRequest, frontPreview(j), road, p, dt, wheelTolerance);
                stepClearance = road.halfWidth-eclassCorridorEdge(x,p);
                node = (j-1)*opt.predictionSubsteps+k;
                if collectClearance
                    clearance(node,:) = stepClearance;
                end
                if forecastHandover
                    crossing = ~handedOver & hypot(x(1,:),x(2,:))<=opt.lowSpeedHandover;
                    handedOver = handedOver | crossing;
                    clearanceReserve = opt.handoverClearance .* handedOver;
                    if capture
                        prediction.handoverTime(crossing) = node*dt;
                    end
                end
                if capture
                    [stepCost, stepParts] = stateCost(x, obs, frontPreview(j), stepClearance, clearanceReserve);
                    parts(1:8,:) = parts(1:8,:) + stepParts / (nSteps*opt.predictionSubsteps);
                    prediction.minimumClearance = min(prediction.minimumClearance,stepClearance);
                    if forecastHandover
                        prediction.minimumClearanceAfterHandover(handedOver) = min( ...
                            prediction.minimumClearanceAfterHandover(handedOver),stepClearance(handedOver));
                    end
                    if ~isempty(wheelTolerance)
                        prediction.maxWheelResidual = max(prediction.maxWheelResidual,max(obs.wheelResidual,[],1));
                        prediction.wheelRefinements = prediction.wheelRefinements + sum(obs.wheelRefinements,1);
                    end
                    prediction.peakSlip = max(prediction.peakSlip, ...
                        max(obs.lambda .* (obs.vxWheel > p.absMinSpeed), [], 1));
                else
                    stepCost = stateCost(x, obs, frontPreview(j), stepClearance, clearanceReserve);
                end
                cost = cost + stepCost / (nSteps*opt.predictionSubsteps);
            end
            newSpeed = hypot(x(1, :), x(2, :));
            distance = distance + opt.sampleTime .* (oldSpeed + newSpeed)/2;
            applied = x(10+active, :) ./ scale;
            slewCost = opt.weights.slew .* sum((applied-prev).^2, 1) / nSteps;
            cost = cost + slewCost;
            if capture
                parts(9,:) = parts(9,:) + slewCost;
                if j == 1
                    % The integration output mixes start and end quantities.
                    % A fresh evaluation aligns all channels at t + sampleTime.
                    [~, prediction.first] = eclass7DoFStep(x, appliedRequest, frontPreview(j), road, p, 0);
                    prediction.firstState = x;
                end
            end
            prev = applied;
        end
        tail = max(hypot(x(1, :), x(2, :)).^2-opt.stopSpeed^2, 0) / (2*opt.tailDecel);
        distanceCost = opt.weights.distance .* (distance + tail) / opt.distanceScale;
        cost = cost + distanceCost;
        if capture
            parts(10,:) = distanceCost;
            prediction.terminalSpeed = hypot(x(1, :), x(2, :));
            if forecastHandover
                prediction.minimumClearanceAfterHandover(~handedOver) = NaN;
            end
        end
    end

    function [cost, parts] = stateCost(x, obs, front, clearance, clearanceReserve)
        vx = x(1, :);
        beta = atan2(x(2, :), max(vx, p.slipSpeedFloor));
        % Reduce sideslip weighting as the ABS low-speed threshold is reached.
        lowSpeedWeight = min(vx / p.absMinSpeed, 1);
        course = x(10, :) + beta;
        eR = x(3, :) - vx .* road.curvature;
        betaOver = max(abs(beta) - opt.betaLimit, 0) / opt.betaLimit .* lowSpeedWeight;
        yawOver = max(abs(eR) - opt.yawErrorLimit, 0) / opt.yawErrorLimit;
        roadOver = max(clearanceReserve-clearance, 0) / opt.scales.ey;
        slipCeiling = min(0.35, max(0.11, 0.25 .* obs.mu + 1.2 .* abs(obs.alpha)));
        slipOver = max(obs.lambda - slipCeiling, 0) .* (obs.vxWheel > p.absMinSpeed);
        rearRatio = (-p.b + p.mass*p.a/(p.L*p.Cr).*vx.^2) ./ ...
            (p.a + p.mass*p.b/(p.L*p.Cf).*vx.^2);
        rearRef = min(max(rearRatio .* front, -p.rearMax), p.rearMax);
        w = opt.weights;
        s = opt.scales;
        pathCost = w.path .* (x(9, :)/s.ey).^2;
        courseCost = w.course .* (course/s.course).^2 .* lowSpeedWeight;
        betaCost = w.beta .* (beta/s.beta).^2 .* lowSpeedWeight;
        yawCost = w.yaw .* (eR/s.yaw).^2;
        rearCost = (nCommand == 5) .* w.rear .* ((x(11, :)-rearRef)/p.rearMax).^2;
        stabilityCost = w.stability .* (betaOver.^2 + yawOver.^2);
        corridorCost = w.corridor .* roadOver.^2;
        slipCost = w.slip .* sum((slipOver/s.slip).^2, 1);
        cost = pathCost + courseCost + betaCost + yawCost + rearCost + stabilityCost + corridorCost + slipCost;
        if nargout > 1
            parts = [pathCost; courseCost; betaCost; yawCost; rearCost; stabilityCost; corridorCost; slipCost];
        end
    end
end
