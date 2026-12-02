function [summary, comparison, regression] = summarizeEclassRefinedPrediction(outputRoot, referenceRoot, validationRoot)
%SUMMARIZEECLASSREFINEDPREDICTION Verify the matched wheel and handover tests.
arguments
    outputRoot (1,1) string = fullfile(fileparts(mfilename('fullpath')), 'results', 'carsim_p1_refined')
    referenceRoot (1,1) string = fullfile(fileparts(mfilename('fullpath')), 'results', 'carsim_p0')
    validationRoot (1,1) string = fullfile(fileparts(mfilename('fullpath')), 'results', 'carsim_validation')
end

cases = ["uniform_high", "near_uniform_right_low"];
variants = {["legacy", "wheel", "wheel_handover"], ...
    ["legacy", "wheel", "wheel_handover", "wheel_handover_margin0"]};
p = eclass7DoFParameters();
rows = cell(0,1);
comparison = cell(0,1);
for c = 1:numel(cases)
    source = load(fullfile(referenceRoot,cases(c),'NMPC','eclassCarSimResult.mat'),'result');
    reference = source.result;
    for variant = variants{c}
        R = reference;
        if variant ~= "legacy"
            source = load(fullfile(outputRoot,cases(c),"NMPC_"+variant,'eclassCarSimResult.mat'),'result');
            R = source.result;
            verifyMatched(reference,R);
        end
        [row, detail] = eclassCarSimDiagnostics(R,p);
        row.Variant = variant;
        row.TimeAtExit_s = R.summary.TimeAtExit_s;
        row.ClearanceAtHandover_m = NaN;
        if isfinite(R.run.HandoverTime_s)
            i = find(R.run.t==R.run.HandoverTime_s,1);
            row.ClearanceAtHandover_m = R.road.halfWidth - eclassCorridorEdge(R.run.x(:,i),p);
        end
        row.MaxWheelResidual_radps = NaN;
        row.NumWheelRefinements = NaN;
        row.MinForecastPostHandoverClearance_m = NaN;
        if variant ~= "legacy"
            forecast = [R.run.diagnostics.prediction];
            solverTime = R.run.t([R.run.diagnostics.sample]).';
            residual = reshape([forecast.maxWheelResidual],2,[]).';
            count = reshape([forecast.wheelRefinements],2,[]).';
            assert(all(isfinite(residual) & residual<=R.options.wheelResidualTolerance,'all'), ...
                'A saved wheel step exceeds the implicit residual tolerance.');
            row.MaxWheelResidual_radps = max(residual(:,1));
            row.NumWheelRefinements = sum(count(:,1));
            detail.wheelSteps = table(solverTime,residual(:,1),count(:,1), ...
                'VariableNames',{'SolveTime_s','MaxWheelResidual_radps','NumWheelRefinements'});
            if startsWith(variant,"wheel_handover")
                expectedClearance = 0.10 * (variant=="wheel_handover");
                assert(R.options.handoverClearance==expectedClearance,'Unexpected predicted clearance reserve.');
                handover = reshape([forecast.handoverTime],2,[]).';
                clearance = reshape([forecast.minimumClearanceAfterHandover],2,[]).';
                assert(isequal(isfinite(handover),isfinite(clearance)) && any(isfinite(handover(:,1))), ...
                    'Expected aligned handover and clearance predictions.');
                row.MinForecastPostHandoverClearance_m = min(clearance(:,1),[],'omitnan');
                detail.handover = table(solverTime,handover(:,1),clearance(:,1), ...
                    'VariableNames',{'SolveTime_s','HandoverOffset_s','MinPostHandoverClearance_m'});
            end
        end
        rows{end+1,1} = row; %#ok<AGROW>
        comparison{end+1,1} = detail; %#ok<AGROW>
    end
end
summary = movevars(vertcat(rows{:}),'Variant','After','Mode');
regression = summarizeRegression(outputRoot,validationRoot,p);
save(fullfile(outputRoot,'eclassRefinedPredictionSummary.mat'),'summary','comparison','regression');
disp(summary);
disp(regression);
end

function regression = summarizeRegression(outputRoot,validationRoot,p)
cases = ["uniform_low_020", "strong_split_reversed"];
variants = ["legacy", "wheel", "wheel_handover"];
rows = cell(numel(variants),numel(cases));
for c = 1:numel(cases)
    source = load(fullfile(validationRoot,cases(c),'NMPC','eclassCarSimResult.mat'),'result');
    reference = source.result;
    for k = 1:numel(variants)
        R = reference;
        if k > 1
            source = load(fullfile(outputRoot,cases(c),"NMPC_"+variants(k),'eclassCarSimResult.mat'),'result');
            R = source.result;
            verifyMatched(reference,R);
            forecast = [R.run.diagnostics.prediction];
            residual = [forecast.maxWheelResidual];
            assert(all(isfinite(residual) & residual<=R.options.wheelResidualTolerance), ...
                'A saved regression wheel step exceeds the projected residual tolerance.');
        end
        metrics = R.summary(:,{'Case','ComparableDistance_m','DistanceAtExit_m','TimeAtExit_s','PeakSlipAbsActive'});
        metrics.Variant = variants(k);
        metrics.MinBodyClearance_m = R.road.halfWidth-max(eclassCorridorEdge(R.run.x,p));
        metrics.HandoverTime_s = R.run.HandoverTime_s;
        rows{k,c} = metrics;
    end
end
regression = movevars(vertcat(rows{:}),'Variant','After','Case');
end

function verifyMatched(reference,R)
experimental = {'wheelResidualTolerance','compareFeedbackBaseline','handoverClearance','solver'};
original = rmfield(reference.options,intersect(fieldnames(reference.options),experimental));
current = rmfield(R.options,intersect(fieldnames(R.options),experimental));
names = properties(reference.options.solver);
sameSolver = isequal(names,properties(R.options.solver)) && all(cellfun(@(name) ...
    isequaln(reference.options.solver.(name),R.options.solver.(name)),names));
assert(isequaln(original,current) && sameSolver && ...
    isequal(R.road,reference.road) && R.run.mode==reference.run.mode && ...
    norm(R.run.signals(:,1)-reference.run.signals(:,1),inf)<1e-6 && ...
    abs(R.summary.FrontCommand_deg-reference.summary.FrontCommand_deg)<1e-8, ...
    'Unmatched CarSim test settings in %s.',R.summary.Case);
end
