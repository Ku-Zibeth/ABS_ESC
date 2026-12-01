function [force, pureForce] = eclassMFAxis(slip, opposingSlip, z, mu, axisModel)
% Forces here are magnitudes normalized by mu*Fz.
loadBasis = [ones(size(z)), z, z.^2, z.^3];
pure = loadBasis * axisModel.pure;
scaledSlip = min(slip ./ mu, axisModel.pureSlipLimit);
u = exp(pure(:, 1)) .* scaledSlip;
C = 1 + 1 ./ (1 + exp(-pure(:, 2)));
D = exp(pure(:, 3));
E = 1 - exp(pure(:, 4));
pureForce = D .* sin(C .* atan(u - E .* (u - atan(u))));

force = pureForce;
if ~isempty(axisModel.combined)
    m = (mu - 0.6) / 0.4;
    combinedBasis = [ones(size(z)), z, m, z.^2, z .* m, m.^2, m.^3];
    combined = combinedBasis * axisModel.combined;
    u = exp(combined(:, 1)) .* opposingSlip ./ hypot(1, exp(combined(:, 2)) .* slip);
    C = 1 ./ (1 + exp(-combined(:, 3)));
    E = 1 - exp(combined(:, 4));
    force = pureForce .* cos(C .* atan(u - E .* (u - atan(u))));
end
end
