function [summary, steps, regression, regressionSteps] = summarizeEclassCorridor(outputRoot, referenceRoot, legacyRoot)
%SUMMARIZEECLASSCORRIDOR Check physical clearance and all predicted inequalities.
arguments
    outputRoot (1,1) string = fullfile(fileparts(mfilename('fullpath')), 'results', 'carsim_p2')
    referenceRoot (1,1) string = fullfile(fileparts(mfilename('fullpath')), 'results', 'carsim_p1_refined')
    legacyRoot (1,1) string = fullfile(fileparts(mfilename('fullpath')), 'results', 'carsim_validation')
end

p = eclass7DoFParameters();
variants = ["legacy", "wheel", "wheel_corridor_reserve0", "wheel_corridor"];
directories = ["NMPC", "NMPC_wheel", "NMPC_wheel_corridor_reserve0", "NMPC_wheel_corridor"];
[summary, steps] = summarizeCase("strong_split_reversed",variants, ...
    [legacyRoot,referenceRoot,outputRoot,outputRoot],directories,p);
variants = variants([1 2 4]);
directories = directories([1 2 4]);
[opposite, oppositeSteps] = summarizeCase("strong_split",variants, ...
    [legacyRoot,outputRoot,outputRoot],directories,p);
[low, lowSteps] = summarizeCase("uniform_low_020",variants, ...
    [legacyRoot,referenceRoot,outputRoot],directories,p);
regression = [opposite;low];
regressionSteps = [oppositeSteps;lowSteps];
save(fullfile(outputRoot,'eclassCorridorSummary.mat'),'summary','steps','regression','regressionSteps');
disp(summary);
disp(regression);
end

function [summary, steps] = summarizeCase(caseId,variants,roots,directories,p)
source = load(fullfile(roots(2),caseId,directories(2),'eclassCarSimResult.mat'),'result');
reference = source.result;
rows = cell(numel(variants),1);
steps = cell(numel(variants),1);
for k = 1:numel(variants)
    source = load(fullfile(roots(k),caseId,directories(k),'eclassCarSimResult.mat'),'result');
    R = source.result;
    assert(isequal(R.road,reference.road) && R.run.mode==reference.run.mode && ...
        norm(R.run.signals(:,1)-reference.run.signals(:,1),inf)<1e-6 && ...
        abs(R.summary.FrontCommand_deg-reference.summary.FrontCommand_deg)<1e-8 && ...
        R.options.lowSpeedHandover==reference.options.lowSpeedHandover, 'Unmatched CarSim conditions.');
    row = R.summary(:,{'Case','ComparableDistance_m','DistanceAtExit_m','TimeAtExit_s','PeakSlipAbsActive'});
    row.Variant = variants(k);
    row.MinBodyClearance_m = R.road.halfWidth-max(eclassCorridorEdge(R.run.x,p));
    row.HandoverTime_s = R.run.HandoverTime_s;
    row.Reserve_m = NaN;
    row.MaxSelectedSlack_m = NaN;
    row.SolvesWithSlack = NaN;
    row.RejectedPlans = nnz(~R.run.solver.Accepted);
    if isfield(R.options,'corridorReserve')
        trialOptions = rmfield(R.options,{'corridorReserve','corridorSlackWeight','solver'});
        referenceOptions = rmfield(reference.options,'solver');
        solverNames = properties(reference.options.solver);
        sameSolver = isequal(solverNames,properties(R.options.solver)) && all(cellfun(@(name) ...
            isequaln(reference.options.solver.(name),R.options.solver.(name)),solverNames));
        assert(isequaln(trialOptions,referenceOptions) && sameSolver, 'Unmatched controller settings.');
        eclassCarSimDiagnostics(R,p);
        steps{k} = eclassCorridorDiagnostics(R);
        row.Reserve_m = R.options.corridorReserve;
        row.MaxSelectedSlack_m = max(steps{k}.SelectedSlack_m);
        row.SolvesWithSlack = nnz(steps{k}.SelectedSlack_m>1e-5);
    end
    rows{k} = row;
end
summary = movevars(vertcat(rows{:}),'Variant','After','Case');
end
