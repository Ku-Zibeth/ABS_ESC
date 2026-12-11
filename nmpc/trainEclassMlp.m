function [model, metrics] = trainEclassMlp(gridRoot,outputRoot,collectionRoot,training)
%TRAINECLASSMLP Fit the five-command policy to CarSim expert trajectories.
% StratifiedReferenceRoot freezes the V2 normalization and source totals.
% Unassisted uses label-only rollouts and verified runs with no intervention.
arguments
    gridRoot (1,1) string = fullfile(fileparts(mfilename('fullpath')),'results','carsim_mu_grid_v50_expert')
    outputRoot (1,1) string = fullfile(fileparts(mfilename('fullpath')),'results','carsim_mlp_v50')
    collectionRoot (1,1) string = ""
    training.StratifiedReferenceRoot (1,1) string = ""
    training.Unassisted (1,1) logical = false
end
assert(~training.Unassisted || (collectionRoot~="" && training.StratifiedReferenceRoot~=""), ...
    'Unassisted training requires its collection directory and the archived V2 experiment.');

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
labelAudit = table();
if collectionRoot ~= ""
    [extra,Xextra,Yextra,textra,sourceStudentId,labelAudit] = loadDagger(collectionRoot,p,training);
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
stratified = training.StratifiedReferenceRoot~="";
sampling = table();
if stratified
    [sampling,groups,center,scale] = ablationSampling(training,cases,caseIndex,train,X,Y,sourceStudentId);
    epochSize = sum(sampling.SamplesPerEpoch);
else
    center = mean(X(train,:),1);
    scale = std(X(train,:),0,1);
    scale(scale<1e-9) = 1;
    epochSize = nnz(train);
end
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
    'ValidationFrequency',ceil(epochSize/batchSize),'ValidationPatience',20, ...
    'OutputNetwork','best-validation','Verbose',false,'Plots','none');
sampleCounts = arrayfun(@(name)nnz(split==name),splitNames);
fprintf('Training 17-64-64-5 MLP | episodes %d/%d/%d | samples %d/%d/%d\n', ...
    caseCounts(1),caseCounts(2),caseCounts(3),sampleCounts(1),sampleCounts(2),sampleCounts(3));
if stratified
    disp(sampling);
    % Keep batch sampling independent of the network's initialization seed.
    stream = RandStream('mt19937ar','Seed',2026);
    ds = EclassStratifiedDatastore(Xscaled(train,:),Yscaled(train,:),groups,sampling.SamplesPerEpoch,batchSize,stream);
    [net,info] = trainnet(ds,layers,'mse',options);
else
    [net,info] = trainnet(Xscaled(train,:),Yscaled(train,:),layers,'mse',options);
end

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
    'sourceStudentId','collectionRoot','training','sampling');
writetable(cases,fullfile(outputRoot,'eclassMlpCases.csv'));
writetable(metrics,fullfile(outputRoot,'eclassMlpOfflineMetrics.csv'));
if stratified
    writetable(sampling,fullfile(outputRoot,'eclassMlpSampling.csv'));
    writetable(labelAudit,fullfile(outputRoot,'eclassMlpLabelAudit.csv'));
end
disp(metrics);
end

function [sampling,groups,center,scale] = ablationSampling(training,cases,caseIndex,train,X,Y,studentId)
root = training.StratifiedReferenceRoot;
ref = load(fullfile(root,'eclassMlpDataset.mat'),'cases','caseIndex','X','Y');
checkpoint = load(fullfile(root,'eclassMlpModel.mat'),'model','sourceStudentId');
assert(studentId==checkpoint.sourceStudentId && ...
    isequal(cases(:,{'Case','Split','Source'}),ref.cases(:,{'Case','Split','Source'})), ...
    'Ablation changed the student, road pairs, or trajectory split.');
if training.Unassisted
    refExpert = ref.cases.Source(ref.caseIndex)=="Expert";
    expert = cases.Source(caseIndex)=="Expert";
    assert(isequal(X(expert,:),ref.X(refExpert,:)) && isequal(Y(expert,:),ref.Y(refExpert,:)), ...
        'Unassisted collection changed the original expert data.');
else
    assert(isequal(X,ref.X) && isequal(Y,ref.Y),'Stratification must use the exact archived S1 samples.');
end
center = checkpoint.model.inputMean.';
scale = checkpoint.model.inputScale.';
orientation = sign(cases.MuLeft-cases.MuRight)+2;
byCase = orientation+3*(cases.Source=="DAgger");
groups = byCase(caseIndex(train));
refTrain = ref.cases.Split=="Train";
refCounts = accumarray(byCase(refTrain),ref.cases.Samples(refTrain),[6,1]);
targets = refCounts;
for left = [1,4]
    total = refCounts(left)+refCounts(left+2);
    targets([left,left+2]) = [floor(total/2);ceil(total/2)];
end
source = repelem(["Expert";"DAgger"],3);
direction = repmat(["LeftLow";"Uniform";"RightLow"],2,1);
available = accumarray(groups,1,[6,1]);
sampling = table(source,direction,available,refCounts,targets, ...
    'VariableNames',{'Source','Orientation','Available','S1Samples','SamplesPerEpoch'});
end

function [cases,features,targets,times,studentId,audit] = loadDagger(collectionRoot,p,training)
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
unassisted = training.Unassisted;
experiment = "collect";
if unassisted
    experiment = "collect_unassisted";
    reference = load(fullfile(training.StratifiedReferenceRoot,'eclassMlpModel.mat'),'sourceStudentId');
    archive = eclassMlpUnassistedRollouts(training.StratifiedReferenceRoot,reference.sourceStudentId);
end
auditRows = cell(height(cases),1);
for k = 1:height(cases)
    file = dir(fullfile(collectionRoot,cases.Case(k),"MLP_*_"+experiment,'eclassCarSimResult.mat'));
    source = experiment;
    if isempty(file) && unassisted
        path = archive.File(archive.Case==cases.Case(k));
        assert(isscalar(path),'Missing unassisted collection result in %s.',cases.Case(k));
        source = "archive_no_fallback";
    else
        assert(isscalar(file),'Expected one collection result in %s.',cases.Case(k));
        path = fullfile(file.folder,file.name);
    end
    d = load(path,'result');
    R = d.result;
    U = R.run;
    if k==1
        studentId = R.studentModelId;
    end
    assert(R.studentModelId==studentId && (R.mlpExperiment==experiment || source=="archive_no_fallback") && ...
        R.summary.Case==cases.Case(k) && R.road.muLeft==cases.MuLeft(k) && ...
        R.road.muRight==cases.MuRight(k),'Unmatched collection run %s.',cases.Case(k));
    log = U.mlpSupervisor;
    sample = log.Sample.';
    assert(isequal(sample,1+(0:numel(sample)-1)*R.options.plantSubsteps) && ...
        (isnan(U.HandoverTime_s) || all(U.t(sample)<U.HandoverTime_s)), ...
        'Misaligned expert labels in %s.',cases.Case(k));
    clearance = eclassRectClearance(U.x,R.road,p);
    firstExit = find(clearance<0,1);
    if isempty(firstExit), firstExit = inf; end
    if unassisted
        assert(~any(log.TeacherActuated) && isnan(U.MlpFallbackTime_s) && ...
            isequal(log.Sample,U.inference.Sample) && ...
            (isinf(firstExit) || firstExit==numel(U.t)), ...
            'Unassisted collection actuated the teacher or continued past exit in %s.',cases.Case(k));
    end
    % Keep the student's states and the first part of any expert recovery.
    keep = sample<firstExit & log.TeacherClearance_m.'>=0 & ...
        all(isfinite(log.TeacherCommand),2).';
    if unassisted
        keep = keep & isfinite(log.TeacherClearance_m.');
    end
    if isfinite(U.MlpFallbackTime_s)
        keep = keep & U.t(sample)<=U.MlpFallbackTime_s+0.35+1e-9;
    end
    [outcome,~,minClearance,exitTime] = eclassRectStopOutcome(R,p);
    admitted = clearance(sample)<=0.12;
    auditRows{k} = table(cases.Case(k),source,outcome,numel(sample),nnz(keep),nnz(log.TeacherActuated), ...
        nnz(keep & log.TeacherActuated.'),nnz(admitted),nnz(keep & admitted), ...
        nnz(log.TeacherClearance_m<0 | ~isfinite(log.TeacherClearance_m)), ...
        nnz(~all(isfinite(log.TeacherCommand),2)),minClearance,exitTime,U.MlpFallbackTime_s, ...
        'VariableNames',{'Case','CollectionSource','RolloutOutcome','Queried','Retained','TeacherActuated','RetainedTeacherActuated', ...
        'QueriedWithin12cm','RetainedWithin12cm','RejectedPredictedClearance','NonfiniteCommand', ...
        'MinClearance_m','FirstExitTime_s','FallbackTime_s'});
    sample = sample(keep);
    assert(unassisted || ~isempty(sample),'No usable recovery labels in %s.',cases.Case(k));
    features{k} = eclassMlpFeatures(U.x(:,sample),deg2rad(R.summary.FrontCommand_deg),R.road).';
    targets{k} = log.TeacherCommand(keep,:);
    times{k} = U.t(sample).';
    cases.Samples(k) = numel(sample);
end
audit = vertcat(auditRows{:});
fprintf('DAgger labels: %d from %d off-grid rollouts.\n',sum(cases.Samples),height(cases));
end
