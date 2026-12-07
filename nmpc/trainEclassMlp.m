function [model, metrics] = trainEclassMlp(gridRoot,outputRoot,collectionRoot)
%TRAINECLASSMLP Fit the five-command policy to CarSim expert trajectories.
arguments
    gridRoot (1,1) string = fullfile(fileparts(mfilename('fullpath')),'results','carsim_mu_grid_v50_expert')
    outputRoot (1,1) string = fullfile(fileparts(mfilename('fullpath')),'results','carsim_mlp_v50')
    collectionRoot (1,1) string = ""
end

p = eclass7DoFParameters();
[road,opt] = eclassSplitMuScenario();
actionScale = [p.rearMax;p.brakeMax];
source = load(fullfile(gridRoot,'eclassMuGridSummary.mat'),'summary');
cases = source.summary(:,{'Case','MuLeft','MuRight'});
assert(height(cases)==81 && numel(unique(cases.Case))==81,'Expected the complete expert grid.');
pair = round(10*[cases.MuLeft,cases.MuRight]);
% Keep the closest approaches, highest tracking errors and longest slip
% event in the test set, with other holdouts spread over the grid.
testPairs = [2 5; 2 10; 3 5; 4 2; 4 7; 5 6; 6 2; 7 7; 8 8; 9 4; 9 9; 10 2];
validationPairs = [2 6; 2 9; 3 2; 3 7; 4 4; 5 2; 5 9; 6 6; 7 2; 7 8; 8 10; 10 8];
cases.Split = repmat("Train",height(cases),1);
cases.Split(ismember(pair,validationPairs,'rows')) = "Validation";
cases.Split(ismember(pair,testPairs,'rows')) = "Test";
splitNames = ["Train";"Validation";"Test"];
caseCounts = arrayfun(@(split)nnz(cases.Split==split),splitNames);
assert(isequal(caseCounts,[57;12;12]),'Unexpected trajectory split.');
cases.Samples = zeros(height(cases),1);
cases.ExpertClearance_m = nan(height(cases),1);
cases.Source = repmat("Expert",height(cases),1);
features = cell(height(cases),1);
targets = features;
times = features;
for k = 1:height(cases)
    data = load(fullfile(gridRoot,cases.Case(k), ...
        'NMPC_wheel_corridor_triggered_repair_feedback_handover','eclassCarSimResult.mat'),'result');
    R = data.result;
    U = R.run;
    assert(R.summary.Case==cases.Case(k) && U.mode=="NMPC" && ...
        R.road.muLeft==cases.MuLeft(k) && R.road.muRight==cases.MuRight(k) && ...
        R.road.curvature==road.curvature && R.options.initialSpeed==50/3.6 && ...
        R.options.sampleTime==opt.sampleTime && R.options.lowSpeedHandover==opt.lowSpeedHandover && ...
        R.options.repairCorridorSlack && R.options.selectByClearance && R.options.handoverClearance==0.10, ...
        'Unexpected expert settings for %s.',cases.Case(k));
    clearance = min(eclassRectClearance(U.x,R.road,p));
    assert(R.summary.ReachedStop && clearance>=0,'Invalid expert trajectory for %s.',cases.Case(k));
    sample = [U.diagnostics.sample];
    assert(isequal(sample,1+(0:height(U.solver)-1)*R.options.plantSubsteps) && ...
        all(U.t(sample)<U.HandoverTime_s) && numel(sample)==source.summary.DecisionSamples(k), ...
        'Expert sample alignment differs for %s.',cases.Case(k));
    features{k} = eclassMlpFeatures(U.x(:,sample),deg2rad(R.summary.FrontCommand_deg),R.road).';
    targets{k} = U.requested(:,sample).';
    times{k} = U.t(sample).';
    cases.Samples(k) = numel(sample);
    cases.ExpertClearance_m(k) = clearance;
end

sourceStudentId = "";
if collectionRoot ~= ""
    [extra,Xextra,Yextra,textra,sourceStudentId] = loadDagger(collectionRoot,p);
    assert(~any(ismember(extra.Case,cases.Case)),'Supplemental cases overlap the fixed original grid.');
    cases = [cases;extra];
    features = [features;Xextra];
    targets = [targets;Yextra];
    times = [times;textra];
    caseCounts = arrayfun(@(name)nnz(cases.Split==name),splitNames);
end
X = vertcat(features{:});
Y = vertcat(targets{:});
time = vertcat(times{:});
caseIndex = repelem((1:height(cases)).',cases.Samples);
split = cases.Split(caseIndex);
Yscaled = Y./actionScale.';
assert(all(isfinite(X),'all') && all(isfinite(Y),'all') && ...
    all(Yscaled >= [-1,0,0,0,0]-1e-7 & Yscaled <= 1+1e-7,'all'),'Invalid expert inputs or targets.');
train = split=="Train";
validation = split=="Validation";
center = mean(X(train,:),1);
scale = std(X(train,:),0,1);
scale(scale<1e-9) = 1;
Xscaled = single((X-center)./scale);
Yscaled = single(Yscaled);

rng(2026,'twister');
layers = [featureInputLayer(17,'Normalization','none')
    fullyConnectedLayer(64,'Name','hidden1')
    swishLayer
    fullyConnectedLayer(64,'Name','hidden2')
    swishLayer
    fullyConnectedLayer(5,'Name','action')];
batchSize = 128;
options = trainingOptions('adam','ExecutionEnvironment','cpu','InitialLearnRate',1e-3, ...
    'MiniBatchSize',batchSize,'MaxEpochs',160,'Shuffle','every-epoch', ...
    'ValidationData',{Xscaled(validation,:),Yscaled(validation,:)}, ...
    'ValidationFrequency',ceil(nnz(train)/batchSize),'ValidationPatience',20, ...
    'OutputNetwork','best-validation','Verbose',false,'Plots','none');
sampleCounts = arrayfun(@(name)nnz(split==name),splitNames);
fprintf('Training 17-64-64-5 MLP | episodes %d/%d/%d | samples %d/%d/%d\n', ...
    caseCounts(1),caseCounts(2),caseCounts(3),sampleCounts(1),sampleCounts(2),sampleCounts(3));
[net,info] = trainnet(Xscaled(train,:),Yscaled(train,:),layers,'mse',options);

[~,identifier] = fileparts(tempname);
model = struct('id',string(identifier),'inputMean',center.','inputScale',scale.', ...
    'actionScale',actionScale,'sampleTime',opt.sampleTime,'handoverSpeed',opt.lowSpeedHandover, ...
    'initialSpeed',50/3.6,'curvature',road.curvature,'weights',{{}},'biases',{{}});
fc = ["hidden1","hidden2","action"];
for i = 1:numel(fc)
    layer = net.Layers(string({net.Layers.Name})==fc(i));
    model.weights{i} = double(layer.Weights);
    model.biases{i} = double(layer.Bias(:));
end
commands = eclassMlpPredict(model,X.').';
native = predict(net,Xscaled(1:32,:));
native = min(max(native,[-1,0,0,0,0]),1);
assert(max(abs(commands(1:32,:)./actionScale.'-double(native)),[],'all')<1e-5, ...
    'Exported MLP predictions differ from the training network.');

err = (commands-Y).*[180/pi,1,1,1,1];
rmse = zeros(numel(splitNames),5);
mae = rmse;
for i = 1:numel(splitNames)
    subset = err(split==splitNames(i),:);
    rmse(i,:) = sqrt(mean(subset.^2,1));
    mae(i,:) = mean(abs(subset),1);
end
metrics = table(splitNames,caseCounts,sampleCounts,rmse(:,1),rmse(:,2),rmse(:,3),rmse(:,4),rmse(:,5), ...
    'VariableNames',{'Split','Trajectories','Samples','RearRMSE_deg','FL_RMSE_Nm','FR_RMSE_Nm','RL_RMSE_Nm','RR_RMSE_Nm'});
if ~isfolder(outputRoot), mkdir(outputRoot); end
trainingHistory = info.TrainingHistory;
validationHistory = info.ValidationHistory;
save(fullfile(outputRoot,'eclassMlpDataset.mat'),'X','Y','time','caseIndex','cases','gridRoot');
save(fullfile(outputRoot,'eclassMlpModel.mat'),'model','metrics','mae','trainingHistory','validationHistory', ...
    'sourceStudentId','collectionRoot');
writetable(cases,fullfile(outputRoot,'eclassMlpCases.csv'));
writetable(metrics,fullfile(outputRoot,'eclassMlpOfflineMetrics.csv'));
disp(metrics);
end

function [cases,features,targets,times,studentId] = loadDagger(collectionRoot,p)
plan = eclassMlpDaggerCases();
cases = plan(plan.Split=="Collect",:);
cases.Split(:) = "Train";
cases.Samples = zeros(height(cases),1);
cases.ExpertClearance_m = nan(height(cases),1);
cases.Source = repmat("DAgger",height(cases),1);
features = cell(height(cases),1);
targets = features;
times = features;
studentId = "";
for k = 1:height(cases)
    file = dir(fullfile(collectionRoot,cases.Case(k),'MLP_*_collect','eclassCarSimResult.mat'));
    assert(isscalar(file),'Expected one collection result in %s.',cases.Case(k));
    d = load(fullfile(file.folder,file.name),'result');
    R = d.result;
    U = R.run;
    if k==1
        studentId = R.studentModelId;
    end
    assert(R.studentModelId==studentId && R.mlpExperiment=="collect" && ...
        R.summary.Case==cases.Case(k) && R.road.muLeft==cases.MuLeft(k) && ...
        R.road.muRight==cases.MuRight(k),'Unmatched collection run %s.',cases.Case(k));
    log = U.mlpSupervisor;
    sample = log.Sample.';
    assert(isequal(sample,1+(0:numel(sample)-1)*R.options.plantSubsteps) && ...
        (isnan(U.HandoverTime_s) || all(U.t(sample)<U.HandoverTime_s)), ...
        'Misaligned expert labels in %s.',cases.Case(k));
    firstExit = find(eclassRectClearance(U.x,R.road,p)<0,1);
    if isempty(firstExit), firstExit = inf; end
    % Keep the student's states and the first part of any expert recovery.
    keep = sample<firstExit & log.TeacherClearance_m.'>=0 & ...
        all(isfinite(log.TeacherCommand),2).';
    if isfinite(U.MlpFallbackTime_s)
        keep = keep & U.t(sample)<=U.MlpFallbackTime_s+0.35+1e-9;
    end
    sample = sample(keep);
    assert(~isempty(sample),'No usable recovery labels in %s.',cases.Case(k));
    features{k} = eclassMlpFeatures(U.x(:,sample),deg2rad(R.summary.FrontCommand_deg),R.road).';
    targets{k} = log.TeacherCommand(keep,:);
    times{k} = U.t(sample).';
    cases.Samples(k) = numel(sample);
end
fprintf('DAgger labels: %d from %d off-grid rollouts.\n',sum(cases.Samples),height(cases));
end
