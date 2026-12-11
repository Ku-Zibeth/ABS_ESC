function [clearance,edges] = eclassRectClearance(state,road,p)
%ECLASSRECTCLEARANCE Clearance of the full rectangular body on a circular road.
if road.curvature == 0
    clearance = road.halfWidth-eclassCorridorEdge(state,p);
    if nargout>1
        span = p.bodyHalfLength*abs(sin(state(10,:)))+p.bodyWidth/2*abs(cos(state(10,:)));
        edges = road.halfWidth-span+[-state(9,:);state(9,:)];
    end
    return
end
radius = 1/abs(road.curvature);
centerDistance = radius-sign(road.curvature)*state(9,:);
along = abs(centerDistance.*sin(state(10,:)));
across = abs(centerDistance.*cos(state(10,:)));
halfWidth = p.bodyWidth/2;
outer = hypot(along+p.bodyHalfLength,across+halfWidth)-radius;
inner = radius-hypot(max(along-p.bodyHalfLength,0),max(across-halfWidth,0));
clearance = road.halfWidth-max(outer,inner);
if nargout>1
    edges = road.halfWidth-[inner;outer];
end
end
