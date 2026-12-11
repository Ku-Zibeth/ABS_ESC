function summary = summarizeEclassFullSpeedAblation(outputRoot,baselineRoot,expertRoot)
%SUMMARIZEECLASSFULLSPEEDABLATION Pair low-speed refinements with pilot NMPC.
arguments
    outputRoot (1,1) string = fullfile(fileparts(mfilename('fullpath')), ...
        'results','carsim_nmpc_full_speed_low_speed')
    baselineRoot (1,1) string = fullfile(fileparts(mfilename('fullpath')), ...
        'results','carsim_nmpc_full_speed_pilot')
    expertRoot (1,1) string = fullfile(fileparts(mfilename('fullpath')), ...
        'results','carsim_mu_grid_v50_expert')
end
files = dir(fullfile(outputRoot,'**','eclassCarSimResult.mat'));
baselineDirectory = "NMPC_full_speed_wheel_corridor_triggered_repair_feedback_handover";
files = files(~endsWith(string({files.folder}),filesep+baselineDirectory));
assert(~isempty(files),'No completed low-speed variants were found.');
p = eclass7DoFParameters();
rows = cell(numel(files),1);
traces = rows;
baseRows = rows;
baseTraces = rows;
for k = 1:numel(files)
    source = load(fullfile(files(k).folder,files(k).name),'result');
    R = source.result;
    baselineFile = fullfile(baselineRoot,R.summary.Case,baselineDirectory,'eclassCarSimResult.mat');
    if ~isfile(baselineFile)
        baselineFile = fullfile(fileparts(files(k).folder),baselineDirectory,'eclassCarSimResult.mat');
    end
    A = load(baselineFile,'result');
    B = A.result;
    opt = R.options;
    assert(R.options.lowSpeedHandover==0 && isequal(R.road,B.road) && ...
        isequal(R.run.signals(:,1),B.run.signals(:,1)) && ...
        R.summary.FrontCommand_deg==B.summary.FrontCommand_deg,'Unmatched pilot inputs in %s.',R.summary.Case);
    [name,threshold,appliedReserve] = verifyVariant(R,B,opt,p);
    [rows{k},traces{k}] = eclassFullSpeedRunMetrics(R,name,p);
    rows{k}.EffectiveLowSpeedGuardSlip = threshold;
    rows{k}.CorridorReserve_m = opt.corridorReserve;
    rows{k}.PeakAppliedCorridorReserve_m = appliedReserve;
    [baseRows{k},baseTraces{k}] = eclassFullSpeedRunMetrics(B,"FullSpeed",p);
    baseRows{k}.EffectiveLowSpeedGuardSlip = p.absGuardSlip;
    baseRows{k}.CorridorReserve_m = B.options.corridorReserve;
    baseRows{k}.PeakAppliedCorridorReserve_m = appliedConstantReserve(B);
end
base = vertcat(baseRows{:});
[~,index] = unique(base.Case);
base = base(index,:);
summary = sortrows([base;vertcat(rows{:})],{'Case','Policy'});
[~,paired] = ismember(summary.Case,base.Case);
summary.DeltaStopDistance_m = summary.StopDistance_m-base.StopDistance_m(paired);
summary.DeltaMinRectClearance_m = summary.MinRectClearance_m-base.MinRectClearance_m(paired);
summary.DeltaPeakActiveSlipBelow12 = summary.PeakActiveSlipBelow12-base.PeakActiveSlipBelow12(paired);
writetable(summary,fullfile(outputRoot,'eclassFullSpeedLowSpeedSummary.csv'));
summarizeGrip(summary,outputRoot,expertRoot,p);
render(base,baseTraces(index),vertcat(rows{:}),traces,outputRoot);
disp(summary(:,{'Case','Policy','Outcome','StopDistance_m','MinRectClearance_m', ...
    'PeakActiveSlipBelow12','TimeSlipAbove040Below12_s','MeanAbsLowSlipError50ms'}));
end

function [name,threshold,appliedReserve] = verifyVariant(R,B,opt,p)
name = "";
threshold = p.absGuardSlip;
appliedReserve = appliedConstantReserve(R);
customGuard = isfield(opt,'lowSpeedGuardSlip');
if isfield(opt,'lowSpeedPredictionSubsteps')
    sample = [R.run.diagnostics.sample];
    speed = 3.6*hypot(R.run.x(1,sample),R.run.x(2,sample));
    refine = speed<=opt.lowSpeedPredictionThreshold_kmh;
    expected = repmat(opt.predictionSubsteps,size(sample));
    expected(refine) = opt.lowSpeedPredictionSubsteps;
    assert(any(refine) && isequal(expected,[R.run.diagnostics.predictionSubsteps]), ...
        'The scheduled substeps were not used in %s.',R.summary.Case);
    if ~customGuard
        boundary = sample(find(refine,1));
        assert(isequal(R.run.x(:,1:boundary),B.run.x(:,1:boundary)) && ...
            isequal(R.run.requested(:,1:boundary-1),B.run.requested(:,1:boundary-1)), ...
            'The refinement altered the pilot above its activation threshold in %s.',R.summary.Case);
    end
    name = compose("LowPred%d_v%d",opt.lowSpeedPredictionSubsteps,opt.lowSpeedPredictionThreshold_kmh);
end
if customGuard
    if strlength(name)>0, name = name+"_"; end
    name = name+compose("Guard%03d",round(1000*opt.lowSpeedGuardSlip));
    scaleWithGrip = isfield(opt,'scaleGuardWithGrip') && opt.scaleGuardWithGrip;
    threshold = eclassLowSpeedGuardCalibration(R.road,p.absGuardSlip,opt.lowSpeedGuardSlip,scaleWithGrip);
    if scaleWithGrip, name = name+"_Grip"; end
    if isfield(opt,'effectiveLowSpeedGuardSlip')
        assert(opt.effectiveLowSpeedGuardSlip==threshold,'Mismatched effective slip threshold.');
    end
    if threshold<p.absGuardSlip, p.lowSpeedGuardSlip = threshold; end
    if isfield(opt,'lowSpeedGuardStart_kmh')
        p.lowSpeedGuardStart_kmh = opt.lowSpeedGuardStart_kmh;
        name = name+"_GuardStart"+string(opt.lowSpeedGuardStart_kmh);
    end
    U = R.run;
    x = U.x(:,1:end-1);
    steer = deg2rad(U.signals(15:18,1:end-1));
    speed = cos(steer).*(x(1,:)-p.yWheel.*x(3,:))+sin(steer).*(x(2,:)+p.xWheel.*x(3,:));
    assert(isequal(U.guard(:,1:end-1),eclassBrakeGuardMask(-U.signals(19:22,1:end-1),speed,p)), ...
        'The reported actuator guard does not match its settings in %s.',R.summary.Case);
end
assert(strlength(name)>0,'Expected a low-speed calibration in %s.',R.summary.Case);
if opt.corridorReserve~=B.options.corridorReserve
    name = name+compose("_Reserve%03d",round(1000*opt.corridorReserve));
end
if isfield(opt,'corridorReserveRiskCap_m')
    band = opt.corridorReserveRiskBand_m;
    name = name+string(sprintf('_Risk%03d_c%03d_%03d',round(1000*[opt.corridorReserveRiskCap_m,band])));
    diagnostics = R.run.diagnostics;
    active = diagnostics(~cellfun(@isempty,{diagnostics.corridor}));
    if ~isempty(active)
        observed = [active.corridor];
        clearance = eclassRectClearance(R.run.x(:,[active.sample]),R.road,p);
        expected = eclassRiskCorridorReserve(opt,clearance);
        assert(max(abs(expected-[observed.reserve_m]))<1e-12, ...
            'The applied risk-based reserve does not match its settings.');
        appliedReserve = max(expected);
    end
end
end

function reserve = appliedConstantReserve(R)
reserve = R.options.corridorReserve;
if isfield(R.run,'CorridorActivationTime_s') && isnan(R.run.CorridorActivationTime_s)
    reserve = NaN;
end
end

function summarizeGrip(summary,outputRoot,expertRoot,p)
base = summary(summary.Policy=="FullSpeed",:);
rows = cell(height(base),1);
for k = 1:height(base)
    A = base(k,:);
    road = struct('muLeft',A.MuLeft,'muRight',A.MuRight);
    threshold = eclassLowSpeedGuardCalibration(road,p.absGuardSlip,0.34,true);
    G = summary(summary.Case==A.Case & summary.Policy=="Guard340_Grip",:);
    evidence = "DirectRun";
    if isempty(G) && threshold==p.absGuardSlip
        G = A;
        evidence = "EquivalentFullSpeed";
    elseif isempty(G) && threshold==0.34
        G = summary(summary.Case==A.Case & summary.Policy=="Guard340",:);
        evidence = "EquivalentFixedGuard";
    end
    if isempty(G), continue; end
    assert(isscalar(G.EffectiveLowSpeedGuardSlip) && G.EffectiveLowSpeedGuardSlip==threshold, ...
        'The candidate does not match the effective grip threshold in %s.',A.Case);
    source = load(fullfile(expertRoot,A.Case, ...
        'NMPC_wheel_corridor_triggered_repair_feedback_handover','eclassCarSimResult.mat'),'result');
    [expertOutcome,expertDistance,expertClearance] = eclassRectStopOutcome(source.result,p);
    rows{k} = table(A.Case,A.MuLeft,A.MuRight,threshold,evidence,A.Outcome,G.Outcome,expertOutcome, ...
        A.StopDistance_m,G.StopDistance_m,expertDistance,A.MinRectClearance_m,G.MinRectClearance_m, ...
        expertClearance,A.PeakActiveSlipBelow12,G.PeakActiveSlipBelow12,A.TimeSlipAbove040Below12_s, ...
        G.TimeSlipAbove040Below12_s, ...
        'VariableNames',{'Case','MuLeft','MuRight','EffectiveLowSpeedGuardSlip','Evidence', ...
        'OriginalOutcome','GripOutcome','Handover12Outcome','OriginalStop_m','GripStop_m','Handover12Stop_m', ...
        'OriginalClearance_m','GripClearance_m','Handover12Clearance_m','OriginalPeakSlipBelow12', ...
        'GripPeakSlipBelow12','OriginalTimeAbove040Below12_s','GripTimeAbove040Below12_s'});
end
grip = vertcat(rows{:});
if ~isempty(grip), writetable(grip,fullfile(outputRoot,'eclassGripScaledGuardComparison.csv')); end
end

function render(base,baseTraces,variants,traces,outputRoot)
f = figure('Visible','off','Color','white','Position',[65 65 1350 max(410,235*height(base))]);
cleanup = onCleanup(@()close(f));
tiles = tiledlayout(f,height(base),3,'TileSpacing','compact','Padding','compact');
names = ["ActiveSlipBelow12","Clearance_m","BrakeTorque_Nm"];
labels = ["Peak wheel brake slip","Rectangular clearance (m)","Measured total brake torque (Nm)"];
policies = ["FullSpeed";unique(variants.Policy)];
colors = lines(numel(policies));
for k = 1:height(base)
    idx = find(variants.Case==base.Case(k));
    policy = [base.Policy(k);variants.Policy(idx)];
    series = [baseTraces(k);traces(idx)];
    limit = [1,12];
    for j = 1:numel(names)
        ax = nexttile(tiles);
        hold(ax,'on');
        for m = 1:numel(policies)
            index = find(policy==policies(m),1);
            style = '-';
            if m>7, style = '--'; end
            if isempty(index)
                plot(ax,NaN,NaN,'Color',colors(m,:),'LineStyle',style,'LineWidth',1.3,'DisplayName',policies(m));
            else
                R = series{index};
                plot(ax,R.Speed_kmh,R.(names(j)),'Color',colors(m,:),'LineStyle',style,'LineWidth',1.3,'DisplayName',policies(m));
            end
        end
        set(ax,'XDir','reverse');
        xlim(ax,limit);
        grid(ax,'on');
        ylabel(ax,labels(j));
        if j==1
            title(ax,strrep(base.Case(k),"_"," "));
            yline(ax,0.40,'k:','HandleVisibility','off');
        elseif j==2
            yline(ax,0,'k:','HandleVisibility','off');
        end
        if k==height(base), xlabel(ax,'Vehicle speed (km/h)'); end
    end
end
key = legend(ax,'Orientation','horizontal','Box','off','Interpreter','none','NumColumns',4);
key.Layout.Tile = 'south';
title(tiles,'Full-speed NMPC | low-speed prediction and brake guard ablation');
exportgraphics(f,fullfile(outputRoot,'eclassFullSpeedLowSpeed.png'),'Resolution',145);
end
