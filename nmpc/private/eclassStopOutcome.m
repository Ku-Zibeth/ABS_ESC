function outcome = eclassStopOutcome(run, road, opt, p)
%ECLASSSTOPOUTCOME A stop distance is comparable only if the body stays in bounds.
speed = hypot(run.x(1,:), run.x(2,:));
edge = eclassCorridorEdge(run.x, p);
reached = speed(end) <= opt.stopSpeed + 1e-4;
exitIndex = find(edge > road.halfWidth + 1e-8, 1);
exitTime = NaN;
exitDistance = NaN;
if ~isempty(exitIndex)
    prev = max(exitIndex-1, 1);
    fraction = 0;
    if prev < exitIndex
        fraction = max(0, (road.halfWidth-edge(prev))/(edge(exitIndex)-edge(prev)));
    end
    exitTime = run.t(prev) + fraction*(run.t(exitIndex)-run.t(prev));
    exitDistance = run.distance(prev) + fraction*(run.distance(exitIndex)-run.distance(prev));
end
comparable = reached && isempty(exitIndex);
distance = NaN;
if comparable
    distance = run.distance(end);
end
outcome = struct('reached',reached,'comparable',comparable,'distance',distance, ...
    'timeAtExit',exitTime,'distanceAtExit',exitDistance,'maxOverhang',max(max(edge-road.halfWidth),0));
end
