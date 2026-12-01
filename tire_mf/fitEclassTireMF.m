function [model, metrics] = fitEclassTireMF(csvFile)
%FITECLASSTIREMF Fit and validate the steady-state model against VS Tire Tester.
% Offline calibration uses lsqnonlin. Model evaluation uses base MATLAB.

folder = fileparts(mfilename('fullpath'));
if nargin == 0
    csvFile = fullfile(folder, '..', 'EclassTireSweep.csv');
end
data = readmatrix(csvFile, 'NumHeaderLines', 1);
assert(size(data, 2) == 6 && all(isfinite(data), 'all'), 'Unexpected tire CSV format.');
lambda = data(:, 1);
angleDeg = data(:, 2);
Fz = data(:, 3);
mu = data(:, 4);
Fx = data(:, 5);
Fy = data(:, 6);

% Withhold full slices in each input, plus every fully locked sample.
heldLoad = [4500, 7000];
heldMu = [0.3, 0.85];
heldAngle = [3, 10];
held = ismember(Fz, heldLoad) | ismember(mu, heldMu) | ismember(abs(angleDeg), heldAngle);
train = ~held & angleDeg >= 0 & lambda < 1;
absAngle = abs(tand(angleDeg));
forceScale = mu .* Fz;
weight = sqrt(1 - 0.5 .* (Fz < 2000));

% Apply the pure-slip similarity scaling observed in the CarSim data.
% The pure lateral force table holds its 25-deg value from 25 to 26 deg.
model.firstLoadNode = 1961.33;
z = (max(Fz, model.firstLoadNode) - 6000) / 4000;
model.x = struct('pureSlipLimit', 1, 'pure', [], 'combined', []);
model.y = struct('pureSlipLimit', tand(25), 'pure', [], 'combined', []);
options = optimoptions('lsqnonlin', 'Display', 'off', 'MaxIterations', 160, ...
    'MaxFunctionEvaluations', 5500, 'FunctionTolerance', 1e-8);

pureX = train & angleDeg == 0;
pureY = train & lambda == 0;
scaledBrake = lambda ./ mu;
scaledAngle = absAngle ./ mu;
xWeight = weight .* sqrt(1 + 3 .* exp(-((scaledBrake - 0.20) / 0.14).^2));
xWeight(scaledBrake >= 1) = 0.35 .* xWeight(scaledBrake >= 1);
yWeight = weight .* sqrt(1 + exp(-((scaledAngle - 0.13) / 0.12).^2));
yWeight(scaledAngle >= model.y.pureSlipLimit) = 0.55 .* yWeight(scaledAngle >= model.y.pureSlipLimit);

fprintf('Fitting pure longitudinal and lateral curves.\n');
model.x.pure = fitPure(model.x, pureX, lambda, -Fx ./ forceScale, xWeight, z, mu, 26, options);
model.y.pure = fitPure(model.y, pureY, absAngle, -Fy ./ forceScale, yWeight, z, mu, 15, options);

% Keep full sampling near the ABS operating region, then thin the high-slip plateau.
combined = train & angleDeg > 0 & lambda > 0 & (lambda <= 0.32 | mod(round(100*lambda), 3) == 0);
combinedWeight = weight .* sqrt(1 + 1.5 .* (lambda <= 0.3));
fprintf('Fitting the longitudinal and lateral combined-slip weighting functions.\n');
model.x.combined = fitCombined(model.x, combined, lambda, absAngle, -Fx ./ forceScale, ...
    combinedWeight, z, mu, [4, 10], options);
model.y.combined = fitCombined(model.y, combined, absAngle, lambda, -Fy ./ forceScale, ...
    combinedWeight, z, mu, [16, 12], options);

[fitFx, fitFy] = eclassTireMF(lambda, deg2rad(angleDeg), Fz, mu, model);
metrics = validationMetrics(held, lambda, angleDeg, Fz, mu, Fx, Fy, fitFx, fitFy);
save(fullfile(folder, 'eclassTireMFParameters.mat'), 'model', 'metrics', 'heldLoad', 'heldMu', 'heldAngle');
drawValidation(folder, lambda, angleDeg, Fz, mu, Fx, Fy, fitFx, fitFy);
end

function params = fitPure(axisModel, keep, slip, target, w, z, mu, B, options)
slip = slip(keep);
z = z(keep);
mu = mu(keep);
target = target(keep);
w = w(keep);
start = zeros(4, 4);
start(1, :) = [log(B), -0.5, 0, -1.4];
lower = [-1, -5, -0.6, -5; repmat([-1, -2, -0.35, -2], 3, 1)];
upper = [ 6,  4,  0.4,  2; repmat([ 1,  2,  0.35,  2], 3, 1)];
options.TypicalX = ones(size(start));
params = lsqnonlin(@residual, start, lower, upper, options);

    function r = residual(p)
        axisModel.pure = p;
        predicted = eclassMFAxis(slip, 0, z, mu, axisModel);
        r = [w .* (predicted - target); 0.02 .* reshape(p(2:end, :), [], 1)];
    end
end

function params = fitCombined(axisModel, keep, slip, opposing, target, w, z, mu, B, options)
slip = slip(keep);
opposing = opposing(keep);
z = z(keep);
mu = mu(keep);
target = target(keep);
w = w(keep);
start = zeros(7, 4);
start(1, :) = [log(B), 3, 0];
lower = [-1, -3, -3, -4; repmat([-2, -2, -2, -2], 6, 1)];
upper = [ 6,  6,  8,  3; repmat([ 2,  2,  2,  2], 6, 1)];
options.TypicalX = ones(size(start));
params = lsqnonlin(@residual, start, lower, upper, options);

    function r = residual(p)
        axisModel.combined = p;
        predicted = eclassMFAxis(slip, opposing, z, mu, axisModel);
        r = [w .* (predicted - target); 0.15 .* reshape(p(2:end, :), [], 1)];
    end
end

function metrics = validationMetrics(held, lambda, angle, Fz, mu, Fx, Fy, fitFx, fitFy)
main = Fz >= 2000 & Fz <= 9000;
regular = lambda < 1;
labels = ["Held out, main load range"; "Held out, main load and lambda <= 0.30"; ...
    "Held out, low load < 2000 N"; "Held out, high load > 9000 N"; ...
    "Fully locked boundary"; "Held out, pure longitudinal"; "Held out, pure lateral"];
masks = {held & main & regular; held & main & lambda <= 0.30; ...
    held & Fz < 2000 & regular; held & Fz > 9000 & regular; lambda == 1; ...
    held & main & angle == 0 & regular; held & main & lambda == 0};
N = zeros(numel(labels), 1);
rmse = N;
rmseY = N;
normalizedX = N;
normalizedY = N;
for i = 1:numel(labels)
    keep = masks{i};
    N(i) = nnz(keep);
    dx = fitFx(keep) - Fx(keep);
    dy = fitFy(keep) - Fy(keep);
    scale = mu(keep) .* Fz(keep);
    rmse(i) = sqrt(mean(dx.^2));
    rmseY(i) = sqrt(mean(dy.^2));
    normalizedX(i) = 100 * sqrt(mean((dx ./ scale).^2));
    normalizedY(i) = 100 * sqrt(mean((dy ./ scale).^2));
end
metrics.force = table(labels, N, rmse, rmseY, normalizedX, normalizedY, 'VariableNames', ...
    {'Subset', 'Samples', 'FxRMSE_N', 'FyRMSE_N', 'FxRMSE_pctMuFz', 'FyRMSE_pctMuFz'});

pure = held & main & angle == 0 & lambda <= 0.45;
combined = held & main & angle > 0 & lambda <= 0.30;
metrics.purePeak = measurePeaks(pure, 0, lambda, angle, Fz, mu, Fx, fitFx);
% For combined curves require a reference peak inside the window and a drop
% of at least 0.5% of mu*Fz by lambda = 0.30 to exclude near-flat plateaus.
metrics.combinedPeak = measurePeaks(combined, 0.005, lambda, angle, Fz, mu, Fx, fitFx);
for name = ["purePeak", "combinedPeak"]
    peaks = metrics.(name);
    fprintf('%s (%d curves): lambda peak MAE %.4f, max %.4f, peak force MAE %.1f N.\n', ...
        name, height(peaks), mean(abs(peaks.LambdaError)), max(abs(peaks.LambdaError)), ...
        mean(abs(peaks.PeakForceError_N)));
end
disp(metrics.force);
end

function peaks = measurePeaks(keep, minDrop, lambda, angle, Fz, mu, Fx, fitFx)
curves = [Fz(keep), mu(keep), angle(keep)];
[cases, ~, group] = unique(curves, 'rows');
slip = lambda(keep);
reference = -Fx(keep);
prediction = -fitFx(keep);
stats = nan(size(cases, 1), 4);
for i = 1:size(cases, 1)
    match = group == i;
    [s, order] = sort(slip(match));
    ref = reference(match);
    fit = prediction(match);
    ref = ref(order);
    fit = fit(order);
    [refPeak, a] = max(ref);
    if minDrop > 0 && (a == 1 || a == numel(s) || refPeak - ref(end) < minDrop * prod(cases(i, 1:2)))
        continue
    end
    [fitPeak, b] = max(fit);
    stats(i, :) = [s(a), s(b), s(b) - s(a), fitPeak - refPeak];
end
found = isfinite(stats(:, 1));
peaks = array2table([cases(found, :), stats(found, :)], 'VariableNames', ...
    {'Fz_N', 'Mu', 'Alpha_deg', 'CarSimLambdaPeak', 'MFLambdaPeak', 'LambdaError', 'PeakForceError_N'});
end

function drawValidation(folder, lambda, angle, Fz, mu, Fx, Fy, fitFx, fitFy)
fig = figure('Visible', 'off', 'Color', 'white', 'Position', [100, 100, 1060, 720], ...
    'PaperPositionMode', 'auto');
cleanup = onCleanup(@() close(fig));
layout = tiledlayout(fig, 2, 2, 'TileSpacing', 'compact', 'Padding', 'loose');
title(layout, 'E-Class combined-slip Magic Formula | held-out CarSim curves');
loads = [4500, 7000];
frictions = [0.3, 0.85];
for j = 1:2
    pure = Fz == loads(j) & mu == frictions(j) & angle == 0;
    mixed = Fz == loads(j) & mu == frictions(j) & angle == -6;
    ax = nexttile(layout, j);
    plot(ax, lambda(pure), -Fx(pure)/1000, '.', 'DisplayName', 'CarSim, α = 0°', 'Color', [0.20 0.32 0.50]);
    hold(ax, 'on');
    plot(ax, lambda(pure), -fitFx(pure)/1000, 'LineWidth', 1.4, 'DisplayName', 'MF, α = 0°', 'Color', [0.20 0.32 0.50]);
    plot(ax, lambda(mixed), -Fx(mixed)/1000, '.', 'DisplayName', 'CarSim, α = −6°', 'Color', [0.72 0.29 0.10]);
    plot(ax, lambda(mixed), -fitFx(mixed)/1000, 'LineWidth', 1.4, 'DisplayName', 'MF, α = −6°', 'Color', [0.72 0.29 0.10]);
    ylabel(ax, 'Braking force magnitude (kN)');
    title(ax, sprintf('F_{z} = %.1f kN, μ = %.2f', loads(j)/1000, frictions(j)));
    legend(ax, 'Location', 'southeast', 'Box', 'off', 'Interpreter', 'none');
    grid(ax, 'on');
    limits = ylim(ax);
    ylim(ax, [0, limits(2)]);

    ax = nexttile(layout, 2+j);
    plot(ax, lambda(mixed), Fy(mixed)/1000, '.', 'DisplayName', 'CarSim, α = −6°', 'Color', [0.72 0.29 0.10]);
    hold(ax, 'on');
    plot(ax, lambda(mixed), fitFy(mixed)/1000, 'LineWidth', 1.4, 'DisplayName', 'MF, α = −6°', 'Color', [0.72 0.29 0.10]);
    xlabel(ax, 'Braking slip ratio');
    ylabel(ax, 'Lateral force (kN)');
    legend(ax, 'Location', 'northeast', 'Box', 'off', 'Interpreter', 'none');
    grid(ax, 'on');
end
print(fig, fullfile(folder, 'eclassTireMFValidation.png'), '-dpng', '-r160');
end
