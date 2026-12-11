function summary = eclassMlpS3ChannelAblation(phase,outputRoot)
%ECLASSMLPS3CHANNELABLATION Swap rear steer and four-wheel brake outputs in feedback.
arguments
    phase (1,1) string {mustBeMember(phase,["prepare","summarize"])}
    outputRoot (1,1) string = fullfile(fileparts(mfilename('fullpath')), ...
        'results','carsim_mlp_v50_dagger_ablation')
end
folder = fullfile(outputRoot,'s3_failure_diagnostic','channel_ablation');
ids = ["muL_020_muR_090_v_050";"muL_021_muR_093_v_050"];
policies = ["S2","S3","RearS2BrakeS3","RearS3BrakeS2"];
s2 = load(fullfile(outputRoot,'S2','eclassMlpModel.mat'),'model');
s3 = load(fullfile(outputRoot,'S3','eclassMlpModel.mat'),'model');
models = [s2.model,s3.model,combine(s2.model,s3.model,policies(3)), ...
    combine(s3.model,s2.model,policies(4))];
roots = [fullfile(outputRoot,policies(1:2)),fullfile(folder,policies(3:4))];
if phase=="prepare"
    source = load(fullfile(roots(1),ids(1),"MLP_"+models(1).id,'eclassCarSimResult.mat'),'result');
    R = source.result;
    X = eclassMlpFeatures(R.run.x(:,R.run.inference.Sample),deg2rad(R.summary.FrontCommand_deg),R.road);
    action = {eclassMlpPredict(models(1),X),eclassMlpPredict(models(2),X)};
    for j = 3:4
        model = models(j);
        expected = [action{j-2}(1,:);action{5-j}(2:5,:)];
        assert(max(abs(eclassMlpPredict(model,X)-expected),[],'all')<1e-8, ...
            'The composed network changed the selected output channels.');
        if ~isfolder(roots(j)), mkdir(roots(j)); end
        save(fullfile(roots(j),'eclassMlpModel.mat'),'model');
    end
    summary = table();
    return
end
p = eclass7DoFParameters();
rows = cell(numel(ids),numel(models));
for k = 1:numel(ids)
    for j = 1:numel(models)
        path = fullfile(roots(j),ids(k),"MLP_"+models(j).id,'eclassCarSimResult.mat');
        data = load(path,'result');
        R = data.result;
        if j==1, reference = R; end
        assert(R.studentModelId==models(j).id && R.mlpExperiment=="plain" && ...
            isequal(R.road,reference.road) && isequal(R.run.signals(:,1),reference.run.signals(:,1)) && ...
            R.options.lowSpeedHandover==reference.options.lowSpeedHandover, 'Unmatched channel ablation in %s.',path);
        [outcome,distance,clearance,exitTime] = eclassRectStopOutcome(R,p);
        rows{k,j} = table(ids(k),policies(j),outcome,clearance,distance,exitTime,R.run.HandoverTime_s, ...
            R.summary.MaxAbsEy_m,R.summary.PeakSlipAbsActive, ...
            'VariableNames',{'Case','Policy','Outcome','MinClearance_m','StopDistance_m','ExitTime_s', ...
                'HandoverTime_s','MaxAbsEy_m','PeakSlip'});
    end
end
summary = vertcat(rows{:});
writetable(summary,fullfile(folder,'channelSwap.csv'));
disp(summary);
end

function model = combine(rear,brake,id)
assert(isequal(rear.inputMean,brake.inputMean) && isequal(rear.inputScale,brake.inputScale) && ...
    isequal(rear.actionScale,brake.actionScale),'Channel composition requires common scaling.');
model = rear;
model.id = id;
model.weights{1} = [rear.weights{1};brake.weights{1}];
model.biases{1} = [rear.biases{1};brake.biases{1}];
for layer = 2:numel(rear.weights)
    model.weights{layer} = blkdiag(rear.weights{layer},brake.weights{layer});
    model.biases{layer} = [rear.biases{layer};brake.biases{layer}];
end
% Keep rear steer from the first model and the four torques from the second.
model.weights{end} = model.weights{end}([1,7:10],:);
model.biases{end} = model.biases{end}([1,7:10]);
end
