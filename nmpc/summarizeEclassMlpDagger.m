function summary = summarizeEclassMlpDagger(outputRoot,baselineRoot,allGuarded)
%SUMMARIZEECLASSMLPDAGGER Compare the two MLPs and the guarded baseline.
arguments
    outputRoot (1,1) string = fullfile(fileparts(mfilename('fullpath')),'results','carsim_mlp_v50_dagger')
    baselineRoot (1,1) string = fullfile(fileparts(mfilename('fullpath')),'results','carsim_mlp_v50')
    allGuarded (1,1) logical = false
end
p = eclass7DoFParameters();
baseline = load(fullfile(baselineRoot,'eclassMlpModel.mat'),'model');
trained = load(fullfile(outputRoot,'eclassMlpModel.mat'),'model','sourceStudentId');
assert(trained.sourceStudentId==baseline.model.id,'Collection used another baseline model.');
baseData = load(fullfile(baselineRoot,'eclassMlpDataset.mat'),'cases');
augmented = load(fullfile(outputRoot,'eclassMlpDataset.mat'),'cases');
assert(isequal(augmented.cases.Case(augmented.cases.Split=="Test"), ...
    baseData.cases.Case(baseData.cases.Split=="Test")) && ...
    isequal(augmented.cases.Case(augmented.cases.Split=="Validation"), ...
    baseData.cases.Case(baseData.cases.Split=="Validation")),'Original holdouts changed.');
columns = {'Case','MuLeft','MuRight','Split'};
plan = eclassMlpDaggerCases();
cases = [baseData.cases(baseData.cases.Split~="Train",columns);plan(plan.Split=="IndependentTest",columns)];
assert(~any(ismember(plan.Case(plan.Split=="IndependentTest"),augmented.cases.Case)), ...
    'Independent evaluation cases leaked into training.');
guardCases = compose("muL_%03d_muR_%03d_v_050",[20;20;20;30;90;60;20;100],[50;90;100;20;40;20;60;20]);
rows = cell(height(cases),1);
for k = 1:height(cases)
    c = cases(k,:);
    independent = c.Split=="IndependentTest";
    oldDir = baselineRoot;
    if independent, oldDir = fullfile(outputRoot,'independent_baseline'); end
    B = readRun(oldDir,c.Case,baseline.model.id,"plain");
    V = readRun(outputRoot,c.Case,trained.model.id,"plain");
    verifyMatched(B,V);
    rows{k} = [measure(c,B,"MLP1",p);measure(c,V,"MLP2",p)];
    if allGuarded || independent || ismember(c.Case,guardCases)
        G = readRun(fullfile(outputRoot,'guarded_baseline'),c.Case,baseline.model.id,"guarded");
        verifyMatched(B,G);
        rows{k} = [rows{k};measure(c,G,"MLP1Guarded",p)];
    end
end
summary = vertcat(rows{:});
writetable(summary,fullfile(outputRoot,'eclassMlpDaggerClosedLoop.csv'));
for split = ["Validation","Test","IndependentTest"]
    for mode = ["MLP1","MLP2","MLP1Guarded"]
        z = summary(summary.Split==split & summary.Policy==mode,:);
        fprintf('%-15s %-12s valid %d/%d; fallback %d cases; minimum clearance %.3f m.\n', ...
            split,mode,nnz(z.Outcome=="ValidStop"),height(z),nnz(isfinite(z.FallbackTime_s)),min(z.MinClearance_m));
    end
end
disp(summary(summary.Outcome~="ValidStop", ...
    {'Case','Split','Policy','Outcome','MinClearance_m','FirstExitTime_s','FallbackTime_s'}));
render(summary,guardCases,outputRoot);
end

function R = readRun(root,caseId,id,experiment)
folder = "MLP_"+id;
if experiment~="plain", folder = folder+"_"+experiment; end
data = load(fullfile(root,caseId,folder,'eclassCarSimResult.mat'),'result');
R = data.result;
assert(R.studentModelId==id && R.summary.Case==caseId && ...
    (~isfield(R,'mlpExperiment') || R.mlpExperiment==experiment),'Unmatched MLP result.');
end

function verifyMatched(A,B)
assert(isequal(A.road,B.road) && norm(A.run.signals(:,1)-B.run.signals(:,1),inf)<1e-6 && ...
    abs(A.summary.FrontCommand_deg-B.summary.FrontCommand_deg)<1e-8, ...
    'Unmatched CarSim inputs in %s.',A.summary.Case);
end

function row = measure(c,R,name,p)
[status,distance,clearance,exitTime,exitDistance] = eclassRectStopOutcome(R,p);
fallbackTime = NaN;
share = 0;
if isfield(R.run,'mlpSupervisor')
    S = R.run.mlpSupervisor;
    fallbackTime = R.run.MlpFallbackTime_s;
    share = mean(S.TeacherActuated);
    assert(all(diff(double(S.TeacherActuated))>=0) && isfinite(fallbackTime)==any(S.TeacherActuated), ...
        'Invalid fallback trace in %s.',c.Case);
    if isfinite(fallbackTime)
        sample = S.Sample(S.TeacherActuated);
        assert(fallbackTime==R.run.t(sample(1)) && ...
            isequal(R.run.requested(:,sample).',S.TeacherCommand(S.TeacherActuated,:)), ...
            'Fallback commands were not applied in %s.',c.Case);
    end
end
row = [c,table(name,status,distance,clearance,exitTime,exitDistance,R.summary.MaxAbsEy_m, ...
    R.summary.PeakSlipAbsActive,R.summary.TimeSlipAbove040_s,fallbackTime,share, ...
    'VariableNames',{'Policy','Outcome','StopDistance_m','MinClearance_m','FirstExitTime_s','FirstExitDistance_m', ...
        'MaxAbsEy_m','PeakSlip','TimeSlipAbove040_s','FallbackTime_s','FallbackShare'})];
end

function render(summary,guardCases,outputRoot)
rows = summary(summary.Split=="IndependentTest" | ismember(summary.Case,guardCases(1:4)),:);
cases = unique(rows(:,{'Case','MuLeft','MuRight','Split'}),'stable');
cases = [cases(cases.Split~="IndependentTest",:);cases(cases.Split=="IndependentTest",:)];
policies = ["MLP1","MLP2","MLP1Guarded"];
clearance = nan(height(cases),numel(policies));
for i = 1:numel(policies)
    z = rows(rows.Policy==policies(i),:);
    [matched,index] = ismember(cases.Case,z.Case);
    clearance(matched,i) = z.MinClearance_m(index(matched));
end
f = figure('Visible','off','Color','white','Position',[65 65 1250 560]);
cleanup = onCleanup(@()close(f));
ax = axes(f);
b = bar(ax,clearance,'grouped');
b(1).FaceColor = [0.37 0.43 0.50];
b(2).FaceColor = [0.12 0.45 0.68];
b(3).FaceColor = [0.23 0.57 0.39];
yline(ax,0,'k-','HandleVisibility','off');
xline(ax,4.5,'--','HandleVisibility','off');
grid(ax,'on');
title(ax,{'MLP recovery and NMPC fallback at 50 km/h','Original failures on the left and new off-grid tests on the right'});
ylabel(ax,'Minimum rectangular body clearance (m)');
xlabel(ax,'Left / right friction coefficient');
xticks(ax,1:height(cases));
xticklabels(ax,compose('%.2f/%.2f',cases.MuLeft,cases.MuRight));
legend(ax,b,{'Initial MLP','MLP with DAgger labels','Initial MLP with NMPC fallback'}, ...
    'Location','southoutside','Orientation','horizontal','Box','off');
exportgraphics(f,fullfile(outputRoot,'eclassMlpDaggerClearance.png'),'Resolution',155);
end
