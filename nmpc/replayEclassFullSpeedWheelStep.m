function replay = replayEclassFullSpeedWheelStep(outputRoot,baselineRoot)
%REPLAYECLASSFULLSPEEDWHEELSTEP Hold the saved state and request for 50 ms.
arguments
    outputRoot (1,1) string = fullfile(fileparts(mfilename('fullpath')), ...
        'results','carsim_nmpc_full_speed_low_speed')
    baselineRoot (1,1) string = fullfile(fileparts(mfilename('fullpath')), ...
        'results','carsim_nmpc_full_speed_pilot')
end
ids = ["muL_080_muR_080_v_050","muL_020_muR_100_v_050"];
windows = {[1.85,1.95,2.00,2.10],[2.35,2.50,2.60]};
steps = [3,6,10,20];
names = ["FL","FR","RL","RR"];
p = eclass7DoFParameters();
rows = cell(1,sum(cellfun(@numel,windows)));
k = 0;
for c = 1:numel(ids)
    D = load(fullfile(baselineRoot,ids(c), ...
        'NMPC_full_speed_wheel_corridor_triggered_repair_feedback_handover','eclassCarSimResult.mat'),'result');
    R = D.result;
    U = R.run;
    front = deg2rad(R.summary.FrontCommand_deg);
    for time = windows{c}
        [~,i] = min(abs(U.t-time));
        range = i:i+R.options.plantSubsteps;
        [observed,wheel] = max(max(-U.signals(19:22,range),[],2));
        predicted = zeros(size(steps));
        for j = 1:numel(steps)
            x = U.x(:,i);
            u = U.requested(:,i);
            peaks = zeros(1,steps(j)+1);
            for s = 1:steps(j)
                [x,obs] = eclass7DoFStep(x,u,front,R.road,p,R.options.sampleTime/steps(j),R.options.wheelResidualTolerance);
                peaks(s) = obs.lambda(wheel);
            end
            [~,obs] = eclass7DoFStep(x,u,front,R.road,p,0);
            peaks(end) = obs.lambda(wheel);
            predicted(j) = max(peaks);
        end
        k = k+1;
        rows{k} = [table(ids(c),U.t(i),names(wheel),observed, ...
            'VariableNames',{'Case','Time_s','Wheel','CarSimPeakSlip'}), ...
            array2table(predicted,'VariableNames',cellstr(compose("Pred%dPeakSlip",steps)))];
    end
end
replay = vertcat(rows{:});
if ~isfolder(outputRoot), mkdir(outputRoot); end
writetable(replay,fullfile(outputRoot,'eclassFullSpeedWheelStepReplay.csv'));
end
