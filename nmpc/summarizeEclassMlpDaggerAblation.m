function [summary,groups,paired] = summarizeEclassMlpDaggerAblation(outputRoot,baselineRoot,daggerRoot)
%SUMMARIZEECLASSMLPDAGGERABLATION Pair S2 and S3 with the archived S0 and S1 runs.
arguments
    outputRoot (1,1) string = fullfile(fileparts(mfilename('fullpath')),'results','carsim_mlp_v50_dagger_ablation')
    baselineRoot (1,1) string = fullfile(fileparts(mfilename('fullpath')),'results','carsim_mlp_v50')
    daggerRoot (1,1) string = fullfile(fileparts(mfilename('fullpath')),'results','carsim_mlp_v50_dagger')
end
p = eclass7DoFParameters();
old = readtable(fullfile(daggerRoot,'eclassMlpDaggerClosedLoop.csv'),'TextType','string');
caseColumns = {'Case','MuLeft','MuRight','Split'};
cases = old(old.Policy=="MLP1",caseColumns);
assert(height(cases)==32 && numel(unique(cases.Case))==32,'Expected the archived 32-case evaluation plan.');
roots = [baselineRoot;daggerRoot;fullfile(outputRoot,"S2");fullfile(outputRoot,"S3")];
policies = ["S0";"S1";"S2";"S3"];
archivePolicies = ["MLP1";"MLP2"];
settings = {'initialSpeed','sampleTime','plantSubsteps','lowSpeedHandover','stopSpeed','maxTime'};
directionNames = ["LeftLow","Uniform","RightLow"];
rows = cell(height(cases),numel(policies));
reference = cell(height(cases),1);
for j = 1:numel(policies)
    checkpoint = load(fullfile(roots(j),'eclassMlpModel.mat'),'model');
    for k = 1:height(cases)
        c = cases(k,:);
        runRoot = roots(j);
        if j==1 && c.Split=="IndependentTest", runRoot = fullfile(daggerRoot,'independent_baseline'); end
        data = load(fullfile(runRoot,c.Case,"MLP_"+checkpoint.model.id,'eclassCarSimResult.mat'),'result');
        R = data.result;
        assert(R.studentModelId==checkpoint.model.id && R.summary.Case==c.Case && ...
            (~isfield(R,'mlpExperiment') || R.mlpExperiment=="plain"), ...
            'Invalid evaluation model or unexpected assistance in %s.',c.Case);
        [outcome,distance,clearance,exitTime,exitDistance] = eclassRectStopOutcome(R,p);
        if j==1
            reference{k} = R;
        else
            B = reference{k};
            assert(isequal(R.road,B.road) && R.nativeStep==B.nativeStep && ...
                all(cellfun(@(name)R.options.(name)==B.options.(name),settings)) && ...
                norm(R.run.signals(:,1)-B.run.signals(:,1),inf)<1e-6 && ...
                abs(R.summary.FrontCommand_deg-B.summary.FrontCommand_deg)<1e-8, ...
                'Unmatched CarSim settings or initial conditions in %s.',c.Case);
        end
        if j<=2
            z = old(old.Policy==archivePolicies(j) & old.Case==c.Case,:);
            assert(height(z)==1 && outcome==z.Outcome && abs(clearance-z.MinClearance_m)<1e-10 && ...
                ((isnan(distance) && isnan(z.StopDistance_m)) || abs(distance-z.StopDistance_m)<1e-10), ...
                'Raw result differs from the archived outcome for %s.',c.Case);
        end
        direction = directionNames(sign(c.MuLeft-c.MuRight)+2);
        ey = R.run.x(9,:);
        eyRmse = sqrt(trapz(R.run.t,ey.^2)/(R.run.t(end)-R.run.t(1)));
        rows{k,j} = [c,table(policies(j),direction,outcome,distance,clearance,exitTime,exitDistance, ...
            R.summary.MaxAbsEy_m,eyRmse,R.summary.PeakSlipAbsActive,R.summary.TimeSlipAbove040_s, ...
            'VariableNames',{'Policy','Orientation','Outcome','StopDistance_m','MinClearance_m', ...
                'FirstExitTime_s','FirstExitDistance_m','MaxAbsEy_m','EyRMSE_m','PeakSlip','TimeSlipAbove040_s'})];
    end
end
summary = vertcat(rows{:});
groups = summarizeGroups(summary,policies);
paired = comparePairs(summary,policies);
writetable(summary,fullfile(outputRoot,'eclassMlpAblationClosedLoop.csv'));
writetable(groups,fullfile(outputRoot,'eclassMlpAblationGroups.csv'));
writetable(paired,fullfile(outputRoot,'eclassMlpAblationPaired.csv'));
render(paired,outputRoot);
disp(groups(:,{'Group','Policy','ValidStops','Cases','WorstClearance_m'}));
end

function groups = summarizeGroups(summary,policies)
groupNames = ["All";unique(summary.Split,'stable');unique(summary.Orientation,'stable')];
rows = cell(numel(groupNames),numel(policies));
for i = 1:numel(groupNames)
    g = groupNames(i);
    for j = 1:numel(policies)
        z = summary(summary.Policy==policies(j) & (g=="All" | summary.Split==g | summary.Orientation==g),:);
        rows{i,j} = table(g,policies(j),height(z),nnz(z.Outcome=="ValidStop"),min(z.MinClearance_m), ...
            median(z.MinClearance_m),median(z.StopDistance_m,'omitnan'),median(z.EyRMSE_m),median(z.PeakSlip), ...
            'VariableNames',{'Group','Policy','Cases','ValidStops','WorstClearance_m','MedianClearance_m', ...
                'MedianValidStop_m','MedianEyRMSE_m','MedianPeakSlip'});
    end
end
groups = vertcat(rows{:});
end

function paired = comparePairs(summary,policies)
rows = cell(1,numel(policies)-1);
for j = 1:numel(rows)
    before = summary(summary.Policy==policies(j),:);
    after = summary(summary.Policy==policies(j+1),:);
    assert(isequal(before.Case,after.Case),'Case order differs between policies.');
    changed = double(after.Outcome=="ValidStop")-double(before.Outcome=="ValidStop");
    comparison = repmat(policies(j)+"_to_"+policies(j+1),height(before),1);
    rows{j} = [before(:,{'Case','MuLeft','MuRight','Split','Orientation'}), ...
        table(comparison,before.Outcome,after.Outcome,changed,before.MinClearance_m,after.MinClearance_m, ...
            after.MinClearance_m-before.MinClearance_m,after.StopDistance_m-before.StopDistance_m, ...
            after.EyRMSE_m-before.EyRMSE_m,after.PeakSlip-before.PeakSlip, ...
            'VariableNames',{'Comparison','BeforeOutcome','AfterOutcome','ValidStopChange', ...
                'BeforeClearance_m','AfterClearance_m','DeltaClearance_m','DeltaStopDistance_m', ...
                'DeltaEyRMSE_m','DeltaPeakSlip'})];
end
paired = vertcat(rows{:});
end

function render(paired,outputRoot)
comparisons = unique(paired.Comparison,'stable');
directions = ["LeftLow","Uniform","RightLow"];
labels = ["Left lower","Equal friction","Right lower"];
colors = [0.12 0.40 0.66; 0.42 0.44 0.46; 0.81 0.33 0.14];
f = figure('Visible','off','Color','white','Position',[65 65 1290 505]);
cleanup = onCleanup(@()close(f));
t = tiledlayout(f,1,3,'Padding','compact');
extents = [paired.BeforeClearance_m;paired.AfterClearance_m];
limits = [min(extents)-0.05,max(extents)+0.05];
for j = 1:numel(comparisons)
    ax = nexttile(t);
    hold(ax,'on');
    z = paired(paired.Comparison==comparisons(j),:);
    xline(ax,0,'k:','HandleVisibility','off');
    yline(ax,0,'k:','HandleVisibility','off');
    plot(ax,limits,limits,'k--','HandleVisibility','off');
    for k = 1:numel(directions)
        group = z.Orientation==directions(k);
        scatter(ax,z.BeforeClearance_m(group),z.AfterClearance_m(group),36,colors(k,:),'filled', ...
            'DisplayName',labels(k),'MarkerFaceAlpha',0.8);
    end
    axis(ax,'square');
    xlim(ax,limits);
    ylim(ax,limits);
    grid(ax,'on');
    pair = split(comparisons(j),"_to_");
    xlabel(ax,pair(1)+" minimum clearance (m)");
    ylabel(ax,pair(2)+" minimum clearance (m)");
    title(ax,sprintf('%d gained / %d lost valid stops',nnz(z.ValidStopChange>0),nnz(z.ValidStopChange<0)));
end
key = legend(ax,'Orientation','horizontal','Box','off');
key.Layout.Tile = 'south';
title(t,'DAgger ablation | paired 50 km/h CarSim results');
exportgraphics(f,fullfile(outputRoot,'eclassMlpAblationClearance.png'),'Resolution',155);
end
