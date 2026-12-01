function [next, out] = eclass7DoFStep(state, command, frontSteer, road, p, dt)
%ECLASS7DOFSTEP Advance the E-Class 7DoF model using SI units.
% state is [vx,vy,yawRate,omega(FL,FR,RL,RR),s,ey,epsi,rearAngle,Tb(4)]'.
% command is [rearAngle,Tb(4)]'. Angles are left-positive and Tb is positive
% for braking. Multiple state/command columns are independent predictions.
% dt=0 returns forces and slip at the current state for feedback/diagnostics.

vx = state(1, :);
vy = state(2, :);
r = state(3, :);
omega = state(4:7, :);
ey = state(9, :);
epsi = state(10, :);
rear = moveToward(state(11, :), min(max(command(1, :), -p.rearMax), p.rearMax), ...
    p.rearRate*dt, p.rearRate*dt);
front = frontSteer + zeros(size(vx));
steer = [front; front; rear; rear];
cosSteer = cos(steer);
sinSteer = sin(steer);
vxBody = vx - p.yWheel .* r;
vyBody = vy + p.xWheel .* r;
vxWheel = cosSteer .* vxBody + sinSteer .* vyBody;
vyWheel = -sinSteer .* vxBody + cosSteer .* vyBody;
slipDen = max(vxWheel, p.slipSpeedFloor);
alpha = atan2(vyWheel, slipDen);
lambda = (vxWheel - p.radius .* omega) ./ slipDen;

% Project the wheel locations on the lateral coordinate of the reference road.
yContact = ey + p.xWheel .* sin(epsi) + p.yWheel .* cos(epsi);
leftFraction = (1 + tanh((yContact - road.seamOffset) ./ road.seamWidth)) / 2;
mu = road.muRight + (road.muLeft - road.muRight) .* leftFraction;

% Iterate the quasi-static load transfer twice before advancing the wheels.
Fz = p.staticLoad + zeros(size(alpha));
for i = 1:2
    [Fx, Fy] = wheelForces(lambda, alpha, Fz, mu, p);
    [FxBody, FyBody] = bodyForces(Fx, Fy, sinSteer, cosSteer);
    Fz = loads(sum(FxBody, 1)/p.mass, sum(FyBody, 1)/p.mass, p);
end
[Fx, Fy] = wheelForces(lambda, alpha, Fz, mu, p);
requested = min(max(command(2:5, :), 0), p.brakeMax);
guard = lambda > p.absGuardSlip & vxWheel > p.absMinSpeed;
guardTorque = max(0, -0.7 .* p.radius .* Fx);
requested(guard) = min(requested(guard), guardTorque(guard));
torque = moveToward(state(12:15, :), requested, p.brakeRateDown*dt, p.brakeRateUp*dt);

newOmega = omega;
if dt > 0
    % Backward wheel step at frozen contact velocity. The implicit slope on
    % the ascending force branch handles stiff wheel slip during stopping.
    for i = 1:3
        k = (vxWheel - p.radius .* newOmega) ./ slipDen;
        h = 1e-4;
        allFx = wheelForces([k, k+h], [alpha, alpha], [Fz, Fz], [mu, mu], p);
        n = size(k, 2);
        f = allFx(:, 1:n);
        stiffness = max((f - allFx(:, n+1:end))/h, 0);
        slope = 1 + dt .* p.radius.^2 .* stiffness ./ (p.wheelInertia .* slipDen);
        residual = newOmega - omega + dt .* (torque + p.radius .* f) ./ p.wheelInertia;
        newOmega = max(0, newOmega - residual ./ slope);
    end
    k = (vxWheel - p.radius .* newOmega) ./ slipDen;
    [Fx, Fy] = wheelForces(k, alpha, Fz, mu, p);
end
[FxBody, FyBody] = bodyForces(Fx, Fy, sinSteer, cosSteer);
ax = sum(FxBody, 1)/p.mass;
ay = sum(FyBody, 1)/p.mass;
yawLong = -sum(p.yWheel .* FxBody, 1);
yawLat = sum(p.xWheel .* FyBody, 1);

den = max(1 - road.curvature .* ey, 0.25);
sDot = (vx .* cos(epsi) - vy .* sin(epsi)) ./ den;
eyDot = vx .* sin(epsi) + vy .* cos(epsi);
next = [max(0, vx + dt .* (ax + r .* vy)); vy + dt .* (ay - r .* vx); ...
    r + dt .* (yawLong + yawLat) / p.yawInertia; newOmega; ...
    state(8, :) + dt .* sDot; ey + dt .* eyDot; ...
    epsi + dt .* (r - road.curvature .* sDot); rear; torque];
if nargout > 1
    out = struct('vxWheel', vxWheel, 'lambda', lambda, 'alpha', alpha, 'Fz', Fz, ...
        'mu', mu, 'Fx', Fx, 'Fy', Fy, 'ax', ax, 'ay', ay, 'yawLong', yawLong, ...
        'yawLat', yawLat, 'guard', guard);
end
end

function [Fx, Fy] = wheelForces(lambda, alpha, Fz, mu, p)
% Symmetric small-slip continuation models overrun of a free wheel.
effectiveSlip = max(lambda, -0.025);
[F, Fy] = eclassTireMF(abs(effectiveSlip), alpha, Fz, mu, p.tire);
Fx = sign(effectiveSlip) .* F;
end

function [FxBody, FyBody] = bodyForces(Fx, Fy, s, c)
FxBody = c .* Fx - s .* Fy;
FyBody = s .* Fx + c .* Fy;
end

function Fz = loads(ax, ay, p)
weight = p.mass * p.gravity;
front = min(max(weight*p.b/p.L - p.mass*p.cgHeight/p.L .* ax, 0), weight);
rear = weight - front;
roll = p.mass*p.cgHeight .* ay;
leftF = min(max(front/2 - p.rollFront/p.track(1) .* roll, 0), front);
leftR = min(max(rear/2 - (1-p.rollFront)/p.track(2) .* roll, 0), rear);
Fz = [leftF; front-leftF; leftR; rear-leftR];
end

function value = moveToward(current, requested, maxDown, maxUp)
value = current + min(max(requested-current, -maxDown), maxUp);
end
