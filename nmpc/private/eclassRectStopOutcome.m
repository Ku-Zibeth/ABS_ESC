function [outcome,distance,minimum,exitTime,exitDistance] = eclassRectStopOutcome(R,p)
%ECLASSRECTSTOPOUTCOME Classify a stop with the rectangular vehicle envelope.
clearance = eclassRectClearance(R.run.x,R.road,p);
minimum = min(clearance);
exitTime = NaN;
exitDistance = NaN;
distance = NaN;
first = find(clearance<0,1);
if ~isempty(first)
    outcome = "CorridorExit";
    before = max(first-1,1);
    fraction = 0;
    if before < first
        fraction = clearance(before)/(clearance(before)-clearance(first));
    end
    exitTime = R.run.t(before)+fraction*(R.run.t(first)-R.run.t(before));
    exitDistance = R.run.distance(before)+fraction*(R.run.distance(first)-R.run.distance(before));
elseif R.summary.ReachedStop
    outcome = "ValidStop";
    distance = R.run.distance(end);
else
    outcome = "Timeout";
end
end
