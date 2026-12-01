function [Fx, Fy] = eclassTireMF(lambda, alphaRad, Fz, mu, model)
%ECLASSTIREMF Steady-state combined-slip forces for the E-Class 225/60 R18.
% lambda is positive for braking. alphaRad follows the CarSim sign convention.
% Fz, Fx and Fy are in N. mu is the per-wheel road coefficient (0.2 to 1).
% Inputs may be scalars or arrays of the same size; scalars apply to all wheels.
% Lambda, alpha and mu are clipped to the sampled bounds. Fz is capped at 10 kN.
% For 0 < Fz < 500 N, forces scale linearly to the zero-load boundary.
% Pass eclassTireMFParameters.mat's model struct as the last argument.

outputSize = size(lambda + alphaRad + Fz + mu);
lambda = min(max(lambda, 0), 1) + zeros(outputSize);
alphaRad = min(max(alphaRad, -pi/12), pi/12) + zeros(outputSize);
Fz = min(max(Fz, 0), 10000) + zeros(outputSize);
mu = min(max(mu, 0.2), 1) + zeros(outputSize);

z = (max(Fz(:), model.firstLoadNode) - 6000) / 4000;
slipAngle = abs(tan(alphaRad(:)));
fx = eclassMFAxis(lambda(:), slipAngle, z, mu(:), model.x);
fy = eclassMFAxis(slipAngle, lambda(:), z, mu(:), model.y);
scale = mu(:) .* Fz(:);
Fx = reshape(-scale .* fx, outputSize);
Fy = reshape(-sign(alphaRad(:)) .* scale .* fy, outputSize);
end
