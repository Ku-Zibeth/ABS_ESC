function [command, nextWarm, report, diagnostic] = eclassNmpcMove(state, frontPreview, road, p, opt, warm, baseline)
%ECLASSNMPCMOVE Rear-steer and four brake torque requests from a shooting NMPC.
% Bounds are on normalized requests. Applied angle and torques obey actuator
% rate and slip-release limits inside the rollout and in the closed loop.
% opt.corridorReserve adds a common nonnegative slack, scaled by opt.scales.ey,
% to the body-clearance inequality at every prediction integration node.

if isfield(opt,'lowSpeedPredictionSubsteps') && ...
        3.6*hypot(state(1),state(2))<=opt.lowSpeedPredictionThreshold_kmh
    opt.predictionSubsteps = opt.lowSpeedPredictionSubsteps;
end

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
forecastHandover = isfield(opt,'handoverClearance') && opt.lowSpeedHandover>opt.stopSpeed;
exactCorridor = isfield(opt,'exactCorridorGeometry') && opt.exactCorridorGeometry;
constrainCorridor = isfield(opt,'corridorReserve');
repairSlack = constrainCorridor && isfield(opt,'repairCorridorSlack') && opt.repairCorridorSlack;
selectByClearance = constrainCorridor && isfield(opt,'selectByClearance') && opt.selectByClearance;
dualStart = isfield(opt,'dualStart') && opt.dualStart;
recovery = selectByClearance && exactCorridor && isfield(opt,'corridorRecovery');
seeds = [warm,fallback];
seedPlan = [1,2];
if recovery
    speed = max(state(1),p.slipSpeedFloor);
    beta = atan2(state(2),speed);
    lookahead = opt.corridorRecovery.preview_s;
    course = atan2(-state(9),speed*lookahead);
    yawCorrection = (course-beta-state(10))/lookahead;
    yawReference = state(1)*road.curvature+min(max(yawCorrection,-opt.yawErrorLimit),opt.yawErrorLimit);
    recoveryCommand = eclassBrakeBaseline(state,frontPreview(1),road,p,true,[],false,yawReference);
    recoveryCommand(1) = rearReference(state(1),frontPreview(1));
    recoverySeed = repmat(recoveryCommand(active)./scale,numel(first),1);
    seeds(:,3) = min(max(recoverySeed,lower),upper);
    seedPlan(3) = 5;
end
if constrainCorridor
    [seedCost, seedClearance] = rollout(seeds);
    seedSlack = requiredSlack(seedClearance);
    seedCost = seedCost + opt.corridorSlackWeight .* seedSlack;
    modelCache = struct('q',[],'costGradient',[]);
else
    seedCost = rollout(seeds);
end
startCost = seedCost;
if recovery
    startCost(seedSlack>min(seedSlack)+opt.solver.ConstraintTolerance) = Inf;
end
[bestCost, seed] = min(startCost);
start = seeds(:,seed);
best = start;
planNames = ["warm","constant","feedback","sqp","recovery"];
selected = seedPlan(seed);
bestFallback = selected;
selectedSlack = NaN;
if constrainCorridor
    selectedSlack = seedSlack(seed);
end
primary = solve(start,selectedSlack);
if selectByClearance
    [feedbackCost,feedbackClearance] = rollout(fallback,true,true);
    fallbackSlack = [seedSlack,requiredSlack(feedbackClearance)];
    fallbackCost = [seedCost,feedbackCost+opt.corridorSlackWeight*fallbackSlack(end)];
    fallbackPlan = [seedPlan,3];
    % Prefer the least reserve shortfall. Compare costs within the physical
    % equivalent of the constraint tolerance, including when all plans fit.
    tolerance = opt.solver.ConstraintTolerance;
    eligible = fallbackSlack <= min(fallbackSlack)+tolerance;
    fallbackCost(~eligible) = Inf;
    [bestCost,index] = min(fallbackCost);
    bestFallback = fallbackPlan(index);
    selected = bestFallback;
    selectedSlack = fallbackSlack(index);
    best = fallback;
    if index<=size(seeds,2), best = seeds(:,index); end
end
candidate = primary;
accepted = preferred(primary,bestCost,selectedSlack,1e-8);
secondTried = false;
secondSelected = false;
secondCost = NaN;
if dualStart
    % Seed with tire force at the reference slip and leave transient slip
    % correction to the optimizer. Keep the same yaw-release allocation.
    request = eclassBrakeBaseline(state,frontPreview(1),road,p,true,[],false);
    request(1) = rearReference(state(1),frontPreview(1));
    forceStart = repmat(request(active)./scale,numel(first),1);
    forceStart = min(max(forceStart,lower),upper);
    if norm(forceStart-start,Inf)>1e-12
        secondTried = true;
        slack = NaN;
        if constrainCorridor
            [~,seedClearance] = rollout(forceStart);
            slack = requiredSlack(seedClearance);
        end
        alternative = solve(forceStart,slack);
        secondCost = alternative.cost;
        incumbentCost = bestCost;
        incumbentSlack = selectedSlack;
        if accepted
            incumbentCost = primary.cost;
            incumbentSlack = primary.slack;
        end
        if preferred(alternative,incumbentCost,incumbentSlack,-1e-8)
            candidate = alternative;
            accepted = true;
            secondSelected = true;
        end
    end
end
if accepted
    best = min(max(candidate.q, lower), upper);
    bestCost = candidate.cost;
    selected = 4;
    if constrainCorridor
        selectedSlack = candidate.slack;
    end
end
sequence = reshape(best, nCommand, []);
command = zeros(5, 1);
command(active) = sequence(:, 1) .* scale;
shift = block(min(first+1, numel(block)));
nextWarm = reshape(sequence(:, shift), [], 1);
report = struct('exitFlag', candidate.exitFlag, 'iterations', candidate.iterations, 'accepted', accepted, ...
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
        'warm', warm, 'seed', seedPlan(seed), 'warmCost', seedCost(1), 'sequence', sequence);
    if dualStart
        diagnostic.dualStart = struct('tried',secondTried,'selected',secondSelected, ...
            'primaryCost',primary.cost,'primarySlack',primary.slack,'secondCost',secondCost);
    end
    if isfield(opt,'lowSpeedPredictionSubsteps')
        diagnostic.predictionSubsteps = opt.predictionSubsteps;
    end
    if constrainCorridor
        diagnostic.corridor = struct('clearance_m',clearance,'reserve_m',opt.corridorReserve, ...
            'selectedSlack_m',selectedSlack*opt.scales.ey,'fallbackSlack_m',seedSlack(2)*opt.scales.ey, ...
            'solverSlack_m',candidate.solverSlack*opt.scales.ey, ...
            'solverViolation_m',candidate.solverViolation*opt.scales.ey, ...
            'slackCost',penalty);
        if repairSlack || selectByClearance
            diagnostic.corridor.candidateRepair_m = candidate.repair*opt.scales.ey;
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

    function candidate = solve(initial, initialSlack)
        candidate = struct('slack',NaN,'solverSlack',NaN,'solverViolation',NaN,'repair',0);
        if constrainCorridor
            solver = opt.solver;
            solver.SpecifyConstraintGradient = true;
            [z,cost,flag,info] = fmincon(@corridorObjective,[initial;initialSlack], ...
                [],[],[],[],[lower;0],[upper;Inf],@corridorInequality,solver);
            q = z(1:end-1);
            candidate.solverSlack = z(end);
            feasible = false;
            if all(isfinite(z)) && all(q>=lower-1e-7 & q<=upper+1e-7)
                % Recheck the clipped command that the plant can apply.
                evaluateCorridorModel(min(max(q,lower),upper),false);
                minimum = requiredSlack(modelCache.clearance);
                candidate.solverViolation = minimum-candidate.solverSlack;
                candidate.slack = max(minimum,candidate.solverSlack);
                if repairSlack
                    candidate.slack = minimum;
                    candidate.repair = max(0,candidate.solverViolation);
                end
                cost = modelCache.cost+opt.corridorSlackWeight*candidate.slack;
                feasible = all(isfinite(modelCache.clearance)) && ...
                    (repairSlack || candidate.solverViolation<=opt.solver.ConstraintTolerance);
            end
        else
            [q,cost,flag,info] = fmincon(@objective,initial,[],[],[],[],lower,upper,[],opt.solver);
            feasible = true;
        end
        candidate.q = q;
        candidate.cost = cost;
        candidate.exitFlag = flag;
        candidate.iterations = info.iterations;
        candidate.feasible = feasible && isfinite(cost) && all(isfinite(q)) && ...
            all(q>=lower-1e-7 & q<=upper+1e-7);
    end

    function use = preferred(trial, incumbentCost, incumbentSlack, costTolerance)
        use = trial.feasible && trial.cost<=incumbentCost+costTolerance;
        if selectByClearance
            tolerance = opt.solver.ConstraintTolerance;
            use = trial.feasible && (trial.slack<incumbentSlack-tolerance || ...
                (trial.slack<=incumbentSlack+tolerance && trial.cost<=incumbentCost+costTolerance));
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
            clearance = zeros(nSteps*opt.predictionSubsteps+double(recovery),n);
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
            if isfield(opt,'corridorRecovery')
                prediction.terminalPreviewClearance = nan(1,n);
            end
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
                if exactCorridor
                    stepClearance = eclassRectClearance(x,road,p);
                else
                    stepClearance = road.halfWidth-eclassCorridorEdge(x,p);
                end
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
        if recovery && collectClearance
            % Reserve room for motion toward either boundary beyond the last node.
            terminal = x;
            heading = x(10,:);
            lateralRate = x(1,:).*sin(heading)+x(2,:).*cos(heading);
            progressRate = (x(1,:).*cos(heading)-x(2,:).*sin(heading))./ ...
                max(1-road.curvature*x(9,:),0.25);
            remaining = max(hypot(x(1,:),x(2,:))-opt.stopSpeed,0);
            duration = opt.corridorRecovery.terminal_s*min(remaining/p.absMinSpeed,1);
            terminal(9,:) = x(9,:)+duration.*lateralRate;
            terminal(10,:) = heading+duration.*(x(3,:)-road.curvature*progressRate);
            clearance(end,:) = eclassRectClearance(terminal,road,p);
            if capture
                prediction.minimumClearance = min(prediction.minimumClearance,clearance(end,:));
                prediction.terminalPreviewClearance = clearance(end,:);
            end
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
        rearRef = rearReference(vx,front);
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

    function reference = rearReference(vx, front)
        ratio = (-p.b + p.mass*p.a/(p.L*p.Cr).*vx.^2) ./ ...
            (p.a + p.mass*p.b/(p.L*p.Cf).*vx.^2);
        reference = min(max(ratio.*front,-p.rearMax),p.rearMax);
    end
end
