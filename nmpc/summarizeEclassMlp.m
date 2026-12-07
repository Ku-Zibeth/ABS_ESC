function summary = summarizeEclassMlp(outputRoot,expertRoot)
%SUMMARIZEECLASSMLP Compare the MLP and the expert on the held-out grid cases.
arguments
    outputRoot (1,1) string = fullfile(fileparts(mfilename('fullpath')),'results','carsim_mlp_v50')
    expertRoot (1,1) string = fullfile(fileparts(mfilename('fullpath')),'results','carsim_mu_grid_v50_expert')
end

p = eclass7DoFParameters();
data = load(fullfile(outputRoot,'eclassMlpModel.mat'),'model');
model = data.model;
data = load(fullfile(outputRoot,'eclassMlpDataset.mat'),'cases');
cases = data.cases(data.cases.Split~="Train",{'Case','MuLeft','MuRight','Split'});
rows = cell(height(cases),1);
for k = 1:height(cases)
    file = fullfile(outputRoot,cases.Case(k),"MLP_"+model.id,'eclassCarSimResult.mat');
    if ~isfile(file)
        continue
    end
    student = load(file,'result');
    expert = load(fullfile(expertRoot,cases.Case(k), ...
        'NMPC_wheel_corridor_triggered_repair_feedback_handover','eclassCarSimResult.mat'),'result');
    S = student.result;
    E = expert.result;
    assert(S.studentModelId==model.id && S.summary.Case==E.summary.Case && isequal(S.road,E.road) && ...
        norm(S.run.signals(:,1)-E.run.signals(:,1),inf)<1e-6 && ...
        abs(S.summary.FrontCommand_deg-E.summary.FrontCommand_deg)<1e-8, ...
        'Unmatched conditions in %s.',cases.Case(k));
    sample = S.run.inference.Sample.';
    front = deg2rad(S.summary.FrontCommand_deg);
    request = eclassMlpPredict(model,eclassMlpFeatures(S.run.x(:,sample),front,S.road));
    assert(max(abs((request-S.run.requested(:,sample))./model.actionScale),[],'all')<1e-10 && ...
        isequal(sample,1+(0:numel(sample)-1)*S.options.plantSubsteps) && ...
        (isnan(S.run.HandoverTime_s) || all(S.run.t(sample)<S.run.HandoverTime_s)), ...
        'Invalid inference trace in %s.',cases.Case(k));

    [outcome,studentStop,clearance,exitTime,exitDistance] = eclassRectStopOutcome(S,p);
    [~,expertStop,expertClearance] = eclassRectStopOutcome(E,p);
    rows{k} = [cases(k,:),table(outcome,studentStop,expertStop,studentStop-expertStop, ...
        clearance,expertClearance,exitTime,exitDistance,S.summary.RawDistance_m, ...
        S.summary.MaxAbsEy_m,E.summary.MaxAbsEy_m, ...
        S.summary.PeakSlipAbsActive,E.summary.PeakSlipAbsActive, ...
        S.summary.TimeSlipAbove040_s,E.summary.TimeSlipAbove040_s, ...
        S.run.HandoverTime_s,1e6*median(S.run.inference.Inference_s), ...
        'VariableNames',{'Outcome','StudentStop_m','ExpertStop_m','StopDelta_m', ...
        'StudentClearance_m','ExpertClearance_m','FirstExitTime_s','FirstExitDistance_m', ...
        'StudentRawDistance_m','StudentMaxEy_m','ExpertMaxEy_m','StudentPeakSlip','ExpertPeakSlip', ...
        'StudentSlip040_s','ExpertSlip040_s','StudentHandoverTime_s','MedianInference_us'})];
end
complete = ~cellfun('isempty',rows);
assert(all(complete),'Expected all %d held-out results. Found %d.',height(cases),nnz(complete));
summary = vertcat(rows{:});
writetable(summary,fullfile(outputRoot,'eclassMlpClosedLoop.csv'));
disp(summary(:,{'Case','Split','Outcome','StudentStop_m','ExpertStop_m', ...
    'StudentClearance_m','ExpertClearance_m','StudentPeakSlip','ExpertPeakSlip'}));
for split = ["Validation","Test"]
    selected = summary.Split==split;
    fprintf('%s closed loop: %d/%d valid stops, %d exits, %d timeouts.\n',split, ...
        nnz(selected & summary.Outcome=="ValidStop"),nnz(selected), ...
        nnz(selected & summary.Outcome=="CorridorExit"),nnz(selected & summary.Outcome=="Timeout"));
end
renderComparison(summary,outputRoot);
end

function renderComparison(summary,outputRoot)
summary = sortrows(summary,{'Split','MuLeft','MuRight'},{'descend','ascend','ascend'});
n = height(summary);
labels = compose('%.1f/%.1f',summary.MuLeft,summary.MuRight);
validationCount = nnz(summary.Split=="Validation");
f = figure('Visible','off','Color','white','Position',[60 60 1400 760]);
cleanup = onCleanup(@()close(f));
layout = tiledlayout(f,2,1,'TileSpacing','compact','Padding','compact');
title(layout,'MLP and expert CarSim performance on held-out friction pairs','FontSize',16);
ax = nexttile(layout);
hb = bar(ax,[summary.ExpertClearance_m,summary.StudentClearance_m],'grouped');
hb(1).FaceColor = [0.28 0.43 0.57]; hb(2).FaceColor = [0.76 0.35 0.18];
yline(ax,0,'k-','HandleVisibility','off');
ylabel(ax,'Minimum body clearance (m)');
title(ax,'Validation on the left and test on the right');
legend(ax,hb,{'Improved NMPC','MLP'},'Location','southeast','Box','off');
ax2 = nexttile(layout);
hp = plot(ax2,1:n,summary.ExpertStop_m,'o','Color',hb(1).FaceColor,'LineWidth',1.3);
hold(ax2,'on');
hs = plot(ax2,1:n,summary.StudentStop_m,'s','Color',hb(2).FaceColor,'LineWidth',1.3);
he = plot(ax2,1:n,summary.FirstExitDistance_m,'x','Color',hb(2).FaceColor,'LineWidth',1.4);
ylabel(ax2,'Travel distance (m)');
xlabel(ax2,'Left / right friction coefficient');
legend(ax2,[hp,hs,he],{'Expert stop','MLP valid stop','MLP first exit'}, ...
    'Location','northeast','Box','off');
for a = [ax,ax2]
    grid(a,'on'); xlim(a,[0.45 n+0.55]);
    xline(a,validationCount+0.5,'--','HandleVisibility','off');
    xticks(a,1:n); xticklabels(a,labels); xtickangle(a,30);
end
exportgraphics(layout,fullfile(outputRoot,'eclassMlpClosedLoop.png'),'Resolution',155);
end
