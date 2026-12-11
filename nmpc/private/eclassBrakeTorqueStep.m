function torque = eclassBrakeTorqueStep(previous,request,Fx,vxWheel,guard,p,dt,state,road)
%ECLASSBRAKETORQUESTEP Apply shared brake limits in prediction and execution.
goal = min(max(request,0),p.brakeMax);
guardTorque = max(0,-0.7.*p.radius.*Fx);
goal(guard) = min(goal(guard),guardTorque(guard));
rise = p.brakeRateUp*dt;
if isfield(p,'lowSpeedBrakeRiseScale')
    % Ease in the normal rise rate from 3 to 8 km/h of wheel ground speed.
    blend = min(max((3.6*vxWheel-3)/5,0),1);
    blend = blend.^2.*(3-2*blend);
    rise = rise.*(p.lowSpeedBrakeRiseScale+(1-p.lowSpeedBrakeRiseScale).*blend);
end
torque = previous+min(max(goal-previous,-p.brakeRateDown*dt),rise);
if isfield(p,'brakeYawBalanceSide')
    % Remove excess inboard braking within this step's remaining release rate.
    lever = p.brakeYawBalanceSide*p.yWheel./p.radius;
    inner = lever>0;
    limit = 0;
    if isfield(p,'brakeYawRelaxation')
        limit = eclassBrakeYawMomentLimit(state,road,p,p.brakeYawRelaxation);
    end
    excess = max(lever.'*torque-limit,0);
    releasable = torque(inner,:)-max(previous(inner,:)-p.brakeRateDown*dt,0);
    capacity = lever(inner).'*releasable;
    fraction = min(excess./max(capacity,eps),1);
    torque(inner,:) = torque(inner,:)-fraction.*releasable;
end
end
