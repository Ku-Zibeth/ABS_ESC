function summary = replayEclassLegacyLowSpeed(outputRoot,archiveFile)
%REPLAYECLASSLEGACYLOWSPEED Compare legacy wheel prediction on saved states.
arguments
    outputRoot (1,1) string = fullfile(fileparts(mfilename('fullpath')), ...
        'results','carsim_nmpc_full_speed_pilot')
    archiveFile (1,1) string = fullfile(fileparts(mfilename('fullpath')), ...
        'results','validation','uniform_high','eclassSplitMuResults.mat')
end
data = load(archiveFile,'result');
R = data.result;
U = R.runs(string({R.runs.mode})=="NMPC");
p = eclass7DoFParameters();
front = R.frontSteer;
baseOpt = R.options;
baseOpt.compareFeedbackBaseline = true;
preview = repmat(front,1,sum(baseOpt.blockLengths));
scale = [p.rearMax;p.brakeMax];
times = [2.60,3.00,4.50];
variants = ["legacy3","refined3","legacy10"];
rows = cell(numel(variants),numel(times));
for i = 1:numel(times)
    [~,sample] = min(abs(U.t-times(i)));
    x = U.x(:,sample);
    seed = eclassBrakeBaseline(x,front,R.road,p,true);
    % Use the same warm start for all predictions at a stored state.
    warm = repmat(x(11:15)./scale,numel(baseOpt.blockLengths),1);
    for j = 1:numel(variants)
        variant = variants(j);
        opt = baseOpt;
        if variant=="refined3", opt.wheelResidualTolerance = 1e-3; end
        if variant=="legacy10", opt.predictionSubsteps = 10; end
        [u,~,status,D] = eclassNmpcMove(x,preview,R.road,p,opt,warm,seed);
        F = D.feedbackBaseline;
        rows{j,i} = table(U.t(sample),variant,3.6*hypot(x(1),x(2)),opt.predictionSubsteps,status.exitFlag, ...
            sum(u(2:5)),sum(seed(2:5)),D.cost(1),D.parts(8,1),D.parts(10,1), ...
            D.cost(2),D.parts(8,2),D.parts(10,2),F.cost,F.parts(8),F.parts(10),F.prediction.peakSlip, ...
            'VariableNames',{'ArchiveTime_s','Prediction','Speed_kmh','Substeps','ExitFlag','SelectedTorque_Nm', ...
                'FeedbackTorque_Nm','SelectedCost','SelectedSlipCost','SelectedDistanceCost','HeldTorqueCost', ...
                'HeldTorqueSlipCost','HeldTorqueDistanceCost','FeedbackCost','FeedbackSlipCost', ...
                'FeedbackDistanceCost','FeedbackPeakSlip'});
    end
end
summary = vertcat(rows{:});
if ~isfolder(outputRoot), mkdir(outputRoot); end
writetable(summary,fullfile(outputRoot,'eclassLegacyLowSpeedReplay.csv'));
disp(summary(:,{'ArchiveTime_s','Prediction','SelectedTorque_Nm','FeedbackSlipCost','FeedbackPeakSlip'}));
end
