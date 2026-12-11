function replay = replayEclassFullSpeedDualStart(outputRoot)
%REPLAYECLASSFULLSPEEDDUALSTART Compare both solves from identical saved states.
arguments
    outputRoot (1,1) string = fullfile(fileparts(mfilename('fullpath')), ...
        'results','carsim_nmpc_full_speed_dual_start')
end
plan = readtable(fullfile(outputRoot,'eclassDualStartPlan.csv'), ...
    'Delimiter',',','ReadVariableNames',true,'TextType','string');
variant = 'NMPC_full_speed_wheel_corridor_triggered_repair_feedback_handover_guard340_grip_rect_rise0.35';
baseRoot = fullfile(outputRoot,'..','carsim_nmpc_full_speed_rect_rise');
baseParameters = eclass7DoFParameters();
rows = cell(height(plan),2);
for c = 1:height(plan)
    D = load(fullfile(baseRoot,plan.Case(c),variant,'eclassCarSimResult.mat'),'result');
    R = D.result;
    U = R.run;
    sample = [U.diagnostics.sample];
    p = baseParameters;
    if R.options.effectiveLowSpeedGuardSlip<p.absGuardSlip
        p.lowSpeedGuardSlip = R.options.effectiveLowSpeedGuardSlip;
    end
    p.lowSpeedBrakeRiseScale = R.options.lowSpeedBrakeRiseScale;
    front = repmat(deg2rad(R.summary.FrontCommand_deg),1,sum(R.options.blockLengths));
    times = [0,plan.ReplayTime_s(c)];
    for j = 1:numel(times)
        [~,k] = min(abs(U.t(sample)-times(j)));
        logged = U.diagnostics(k);
        x = U.x(:,sample(k));
        opt = R.options;
        constrained = ~isempty(logged.corridor);
        if ~constrained
            opt = rmfield(opt,{'corridorReserve','corridorSlackWeight','corridorTrigger'});
        end
        [single,~,singleStatus,S] = eclassNmpcMove(x,front,R.road,p,opt,logged.warm,logged.absDyc);
        assert(norm(single-U.requested(:,sample(k)),Inf)<1e-7 && ...
            abs(S.cost(1)-logged.cost(1))<1e-8 && singleStatus.accepted==logical(U.solver.Accepted(k)), ...
            'The single-start solve did not reproduce %s at %.2f s.',plan.Case(c),U.t(sample(k)));
        opt.dualStart = true;
        [dual,~,~,T] = eclassNmpcMove(x,front,R.road,p,opt,logged.warm,logged.absDyc);
        sSlack = 0;
        tSlack = 0;
        if constrained
            sSlack = S.corridor.selectedSlack_m;
            tSlack = T.corridor.selectedSlack_m;
        end
        tolerance = opt.solver.ConstraintTolerance*opt.scales.ey;
        assert(tSlack<sSlack-tolerance || ...
            (tSlack<=sSlack+tolerance && T.cost(1)<=S.cost(1)+1e-8), ...
            'Dual start selected a worse plan from the same state.');
        rows{c,j} = table(plan.Case(c),U.t(sample(k)),3.6*hypot(x(1),x(2)),constrained, ...
            S.cost(1),T.cost(1),sum(single(2:5)),sum(dual(2:5)),sSlack,tSlack, ...
            S.prediction.minimumClearance(1),T.prediction.minimumClearance(1),T.dualStart.selected, ...
            'VariableNames',{'Case','Time_s','Speed_kmh','CorridorActive','SingleCost','DualCost', ...
            'SingleRequest_Nm','DualRequest_Nm','SingleSlack_m','DualSlack_m', ...
            'SingleClearance_m','DualClearance_m','SecondSelected'});
    end
end
replay = vertcat(rows{:});
writetable(replay,fullfile(outputRoot,'eclassDualStartReplay.csv'));
disp(replay);
end
