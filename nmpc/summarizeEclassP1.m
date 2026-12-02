function [summary, comparison, wheelReplay] = summarizeEclassP1(outputRoot, referenceRoot)
%SUMMARIZEECLASSP1 Verify the CarSim prediction-substep comparison.
arguments
    outputRoot (1,1) string = fullfile(fileparts(mfilename('fullpath')), 'results', 'carsim_p1')
    referenceRoot (1,1) string = fullfile(fileparts(mfilename('fullpath')), 'results', 'carsim_p0')
end

cases = ["uniform_high", "near_uniform_right_low"];
substeps = [12 24];
p = eclass7DoFParameters();
summary = table();
comparison = cell(0,1);
for c = 1:numel(cases)
    file = load(fullfile(referenceRoot,cases(c),'NMPC','eclassCarSimResult.mat'),'result');
    reference = file.result;
    assert(reference.options.predictionSubsteps==3, 'Expected the P0 three-substep reference.');
    [row, detail] = summarizeTrial(reference,p);
    if cases(c) == "near_uniform_right_low"
        wheelReplay = replayWheelResidual(reference,p);
    end
    summary = [summary; row]; %#ok<AGROW>
    comparison{end+1,1} = detail; %#ok<AGROW>

    for count = substeps
        file = load(fullfile(outputRoot,cases(c),"NMPC_pred"+count,'eclassCarSimResult.mat'),'result');
        R = file.result;
        solverNames = properties(reference.options.solver);
        sameSolver = isequal(solverNames,properties(R.options.solver)) && all(cellfun(@(name) ...
            isequaln(R.options.solver.(name),reference.options.solver.(name)),solverNames));
        assert(R.options.predictionSubsteps==count && R.options.compareFeedbackBaseline && ...
            sameSolver && isequaln(rmfield(R.options,{'predictionSubsteps','compareFeedbackBaseline','solver'}), ...
            rmfield(reference.options,{'predictionSubsteps','solver'})), 'Unexpected controller settings in %s.',cases(c));
        assert(isequal(R.road,reference.road) && R.run.mode==reference.run.mode && ...
            abs(R.summary.FrontCommand_deg-reference.summary.FrontCommand_deg)<1e-8 && ...
            norm(R.run.signals(:,1)-reference.run.signals(:,1),inf)<1e-6, ...
            'Initial conditions of the prediction tests differ in %s.',cases(c));
        [row, detail] = summarizeTrial(R,p);
        summary = [summary; row]; %#ok<AGROW>
        comparison{end+1,1} = detail; %#ok<AGROW>
    end
end
summary = movevars(summary,'PredictionSubsteps','After','Mode');
save(fullfile(outputRoot,'eclassP1Summary.mat'),'summary','comparison','wheelReplay');
disp(summary);
disp(wheelReplay);
end

function [row, detail] = summarizeTrial(R, p)
[row, detail] = eclassCarSimDiagnostics(R,p);
row.PredictionSubsteps = R.options.predictionSubsteps;
row.TimeAtExit_s = R.summary.TimeAtExit_s;
row.BodyClearanceAtHandover_m = NaN;
if isfinite(R.run.HandoverTime_s)
    sample = find(R.run.t==R.run.HandoverTime_s,1);
    assert(~isempty(sample), 'Expected handover to occur at a recorded plant sample.');
    row.BodyClearanceAtHandover_m = R.road.halfWidth-eclassCorridorEdge(R.run.x(:,sample),p);
end
end

function replay = replayWheelResidual(R, p)
% Replay the feedback baseline from the 2.50 s near-uniform P0 state.
run = R.run;
[~, index] = min(abs(run.t([run.diagnostics.sample])-2.50));
record = run.diagnostics(index);
state = run.x(:,record.sample);
front = deg2rad(R.summary.FrontCommand_deg);
counts = [3;6;12;24;48];
peakSlip = zeros(size(counts));
maxResidual = zeros(size(counts));
residualEvents = zeros(size(counts));
for n = 1:numel(counts)
    x = state;
    dt = R.options.sampleTime/counts(n);
    request = record.absDyc;
    for k = 1:counts(n)*sum(R.options.blockLengths)
        [next, obs] = eclass7DoFStep(x,request,front,R.road,p,dt);
        residual = next(4:7)-x(4:7) + dt*(next(12:15)+p.radius.*obs.Fx)./p.wheelInertia;
        % A wheel held at zero can have a nonnegative residual at the bound.
        stopped = next(4:7)==0;
        residual(stopped) = min(residual(stopped),0);
        aboveAbs = obs.vxWheel>p.absMinSpeed;
        residual(~aboveAbs) = 0;
        maxResidual(n) = max(maxResidual(n),max(abs(residual)));
        residualEvents(n) = residualEvents(n) + nnz(abs(residual)>1);
        peakSlip(n) = max(peakSlip(n),max(obs.lambda.*aboveAbs));
        x = next;
        request = eclassBrakeBaseline(x,front,R.road,p,true);
    end
end
replay = table(repmat(run.t(record.sample),size(counts)),counts,peakSlip,maxResidual,residualEvents, ...
    'VariableNames',{'InitialTime_s','PredictionSubsteps','PeakSlip','MaxWheelResidual_radps','ResidualAbove1Count'});
end
