function limit = eclassBrakeYawMomentLimit(state,road,p,settings)
%ECLASSBRAKEYAWMOMENTLIMIT Release inward brake moment when the body has room.
clearance = eclassRectClearance(state,road,p);
turn = sign(road.curvature);
heading = state(10,:);
along = (state(1,:).*cos(heading)-state(2,:).*sin(heading)) ./ ...
    max(1-road.curvature*state(9,:),0.25);
yawRateError = state(3,:)-road.curvature*along;
inwardHeading = max(turn*heading,0)+settings.yawLookahead_s*max(turn*yawRateError,0);
margin = (clearance-settings.tightClearance_m)/(settings.openClearance_m-settings.tightClearance_m);
yaw = 1-inwardHeading/settings.inwardHeadingLimit_rad;
limit = settings.maxInwardMoment_Nm*smoothStep(margin).*smoothStep(yaw);
end

function blend = smoothStep(x)
x = min(max(x,0),1);
blend = x.^2.*(3-2*x);
end
