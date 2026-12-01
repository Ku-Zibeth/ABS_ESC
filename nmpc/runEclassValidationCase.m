function result = runEclassValidationCase(caseId, outputRoot)
%RUNECLASSVALIDATIONCASE Run one matched comparison using the default NMPC.
% Case identifiers are listed in the table below. The open-loop front
% input is shared by the three controllers for each scenario.

arguments
    caseId (1,1) string
    outputRoot (1,1) string = fullfile(fileparts(mfilename('fullpath')), 'results', 'validation_low_speed')
end

cases = table( ...
    ["speed_50"; "nominal_60"; "speed_70"; "swap_sides"; "strong_split"; "uniform_high"], ...
    [50; 60; 70; 60; 60; 60], ...
    [0.25; 0.25; 0.25; 0.85; 0.20; 0.85], ...
    [0.85; 0.85; 0.85; 0.25; 1.00; 0.85], ...
    'VariableNames', {'Case', 'InitialSpeed_kmh', 'MuLeft', 'MuRight'});
selected = cases(cases.Case == caseId, :);
assert(height(selected) == 1, 'Unknown validation case: %s.', caseId);

[road, options] = eclassSplitMuScenario();
options.initialSpeed = selected.InitialSpeed_kmh/3.6;
options.distanceScale = options.initialSpeed^2/(2*options.tailDecel);
road.muLeft = selected.MuLeft;
road.muRight = selected.MuRight;
fprintf('%s: left mu %.2f, right mu %.2f.\n', caseId, road.muLeft, road.muRight);
result = runEclassSplitMu(road, options, ["ABS", "ABS+DYC", "NMPC"], fullfile(outputRoot, caseId));
end
