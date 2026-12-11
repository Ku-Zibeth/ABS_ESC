function [summary, maps] = summarizeEclassMuGrid(outputRoot, finalize, experiment, speed_kmh, entryScreenFile, brakeYawAdaptive)
%SUMMARIZEECLASSMUGRID Aggregate one CarSim friction grid with its entry screen.
arguments
    outputRoot (1,1) string = fullfile(fileparts(mfilename('fullpath')), 'results', 'carsim_mu_grid_v50')
    finalize (1,1) logical = false
    experiment (1,1) string {mustBeMember(experiment,["baseline","repair_feedback_handover","full_speed"])} = "baseline"
    speed_kmh (1,1) double {mustBeMember(speed_kmh,[50,60,70])} = 50
    entryScreenFile (1,1) string = ""
    brakeYawAdaptive (1,1) logical = false
end

modeDirectory = "NMPC_wheel_corridor_triggered";
fullSpeed = experiment=="full_speed";
expert = experiment~="baseline";
handover_kmh = 12;
reserve_m = 0.05;
if fullSpeed
    modeDirectory = "NMPC_full_speed_wheel_corridor_triggered_repair_feedback_handover_reserve0.075_guard340_grip_guardstart34";
    handover_kmh = 0;
    reserve_m = 0.075;
elseif expert
    modeDirectory = modeDirectory+"_"+experiment;
end
if brakeYawAdaptive
    assert(fullSpeed,'Adaptive brake yaw requires the full-speed grid.');
    modeDirectory = modeDirectory+"_slipw12_yawadaptive";
end
levels = (2:10)/10;
[left,right] = ndgrid(levels);
ids = compose("muL_%03d_muR_%03d_v_%03d",round(100*left(:)),round(100*right(:)), ...
    repmat(speed_kmh,numel(left),1));
summary = table(ids,left(:),right(:),'VariableNames',{'Case','MuLeft','MuRight'});
n = height(summary);
summary.Status = repmat("Pending",n,1);
eligible = true(n,1);
if speed_kmh~=50
    if strlength(entryScreenFile)==0
        entryScreenFile = fullfile(outputRoot,'..',compose("eclassEntryFeasibility_%03d.csv",speed_kmh));
    end
    screen = readtable(entryScreenFile,'Delimiter',',','ReadVariableNames',true,'TextType','string');
    [present,order] = ismember(ids,screen.Case);
    assert(height(screen)==n && all(present) && all(screen.NominalSpeed_kmh==speed_kmh), ...
        'The entry screen does not match the grid.');
    status = screen.ScreenStatus(order);
    assert(all(ismember(status,["EntryPassed","LateralForceLimit","PreBrakeCondition"])), ...
        'The entry screen contains an unknown status.');
    eligible = status=="EntryPassed";
    summary.Status(~eligible) = status(~eligible);
    summary.NominalSpeed_kmh = repmat(speed_kmh,n,1);
    summary.EntryScreen = status;
end
metrics = {'InitialSpeed_kmh','InitialYaw_degps','FrontCommand_deg','StopDistance_m', ...
    'FirstExitDistance_m','FirstExitTime_s','MinBodyClearance_m','PeakYawError_degps', ...
    'PeakSlip','PeakSlipSpeed_kmh','TimeAnyWheelAbove035_s','TimeAnyWheelAbove040_s', ...
    'PeakSlip_FL','PeakSlip_FR','PeakSlip_RL','PeakSlip_RR', ...
    'TimeAbove035_FL_s','TimeAbove035_FR_s','TimeAbove035_RL_s','TimeAbove035_RR_s', ...
    'CorridorActivated','ActivationTime_s','ActivationSpeed_kmh','ActiveSolves', ...
    'MaxSelectedSlack_m','RejectedSolves','DecisionSamples','HandoverTime_s'};
if fullSpeed
    metrics = [metrics,{'LateralRmse_m','MaxAbsEy_m','PeakActiveSlipBelow12', ...
        'TimeSlipAbove040Below12_s','PeakActiveSlipOverall','TimeSlipAbove040Overall_s', ...
        'LastNmpcSpeed_kmh','ProjectedCorridorOver_m'}];
end
summary = [summary,array2table(nan(n,numel(metrics)),'VariableNames',metrics)];
summary.PeakSlipWheel = strings(n,1);
progressFile = fullfile(outputRoot,'gridProgress.json');
progress = struct('failed',struct());
if isfile(progressFile)
    progress = jsondecode(fileread(progressFile));
end
p = eclass7DoFParameters();
for k = 1:n
    if ~eligible(k), continue; end
    file = fullfile(outputRoot,ids(k),modeDirectory,'eclassCarSimResult.mat');
    if ~isfile(file)
        if isfield(progress.failed,ids(k))
            summary.Status(k) = string(progress.failed.(ids(k)));
        end
        continue
    end
    data = load(file,'result');
    R = data.result;
    assert(R.summary.Case==ids(k) && R.road.muLeft==left(k) && R.road.muRight==right(k) && ...
        R.run.mode=="NMPC" && abs(R.options.initialSpeed*3.6-speed_kmh)<1e-10 && R.road.curvature==1/150 && ...
        R.options.lowSpeedHandover*3.6==handover_kmh && R.options.corridorTrigger==0.08 && ...
        R.options.corridorReserve==reserve_m && R.options.predictionSubsteps==3, ...
        'Unexpected settings in grid case %s.',ids(k));
    assert(isfield(R.options,'repairCorridorSlack')==expert && ...
        isfield(R.options,'selectByClearance')==expert && isfield(R.options,'handoverClearance')==expert, ...
        'Unexpected controller in grid case %s.',ids(k));
    if expert
        assert(R.options.repairCorridorSlack && R.options.selectByClearance && ...
            R.options.handoverClearance==0.10,'Unexpected expert settings in grid case %s.',ids(k));
    end
    if fullSpeed
        threshold = eclassLowSpeedGuardCalibration(R.road,p.absGuardSlip,0.34,true);
        assert(R.options.lowSpeedGuardSlip==0.34 && R.options.scaleGuardWithGrip && ...
            R.options.lowSpeedGuardStart_kmh==34 && R.options.effectiveLowSpeedGuardSlip==threshold, ...
            'Unexpected slip guard in grid case %s.',ids(k));
    end
    if speed_kmh~=50
        q = order(k);
        assert(abs(R.summary.InitialSpeed_kmh-screen.InitialSpeed_kmh(q))<1e-8 && ...
            abs(R.summary.InitialYaw_degps-screen.InitialYaw_degps(q))<1e-8 && ...
            abs(R.summary.FrontCommand_deg-screen.FrontCommand_deg(q))<1e-8 && ...
            R.options.weights.slip==12 && ~isfield(R.options,'dualStart') && ...
            ~isfield(R.options,'exactCorridorGeometry') && ~isfield(R.options,'lowSpeedBrakeRiseScale'), ...
            'Grid policy or entry differs from the frozen comparison in %s.',ids(k));
    end
    assert(isfield(R.options,'brakeYawRelaxation')==brakeYawAdaptive, ...
        'Unexpected adaptive brake yaw settings in %s.',ids(k));
    if brakeYawAdaptive
        assert(R.options.weights.slip==12 && ...
            R.options.brakeYawBalance==(sign(R.road.curvature)*(R.road.muLeft-R.road.muRight)>0), ...
            'Unexpected adaptive brake yaw activation in %s.',ids(k));
    end
    [values,status,peakWheel] = summarizeCase(R,p,fullSpeed);
    summary.Status(k) = status;
    summary{k,metrics} = values;
    summary.PeakSlipWheel(k) = peakWheel;
end

maps = struct('Levels',levels);
for k = 1:numel(metrics)
    name = metrics{k};
    % Rows are left-side coefficients. Columns are right-side coefficients.
    maps.(name) = reshape(summary.(name),size(left));
end
maps.Status = reshape(summary.Status,size(left));
save(fullfile(outputRoot,'eclassMuGridSummary.mat'),'summary','maps');
writetable(summary,fullfile(outputRoot,'eclassMuGridSummary.csv'));
completed = nnz(ismember(summary.Status,["ValidStop","CorridorExit","Timeout"]));
fprintf('CarSim grid at %d km/h: %d/%d admitted runs complete, %d valid stops, %d exits, %d timeouts, %d screened out.\n', ...
    speed_kmh,completed,nnz(eligible),nnz(summary.Status=="ValidStop"), ...
    nnz(summary.Status=="CorridorExit"),nnz(summary.Status=="Timeout"),nnz(~eligible));
if finalize
    renderMaps(maps,outputRoot,completed,nnz(eligible),speed_kmh);
end
end

function [values,status,peakWheel] = summarizeCase(R,p,fullSpeed)
U = R.run;
if fullSpeed
    row = eclassFullSpeedRunMetrics(R,"FullSpeed",p);
    status = row.Outcome;
    exitTime = row.FirstExitTime_s;
    stopDistance = row.StopDistance_m;
    exitDistance = row.FirstExitDistance_m;
    clearance = row.MinRectClearance_m;
else
    [row,~] = eclassCarSimDiagnostics(R,p);
    outcome = eclassStopOutcome(U,R.road,R.options,p);
    assert(isequaln(outcome.distance,R.summary.ComparableDistance_m), 'Stop classification mismatch.');
    status = "Timeout";
    if outcome.comparable
        status = "ValidStop";
    elseif isfinite(outcome.timeAtExit)
        status = "CorridorExit";
    end
    exitTime = outcome.timeAtExit;
    stopDistance = row.StopDistance_m;
    exitDistance = row.DistanceAtExit_m;
    clearance = row.MinBodyClearance_m;
end

steer = deg2rad(U.signals(15:18,:));
wheelSpeed = cos(steer).*(U.x(1,:)-p.yWheel.*U.x(3,:)) + ...
    sin(steer).*(U.x(2,:)+p.xWheel.*U.x(3,:));
slip = -U.signals(19:22,:);
inside = U.t<=exitTime | isnan(exitTime);
slip(~(wheelSpeed>p.absMinSpeed & inside)) = -Inf;
dt = diff(U.t);
if isfinite(exitTime)
    dt = max(0,min(U.t(2:end),exitTime)-U.t(1:end-1));
end
[peak,peakIndex] = max(slip(:));
[wheel,peakSample] = ind2sub(size(slip),peakIndex);
wheels = ["FL","FR","RL","RR"];
peakWheel = wheels(wheel);
peakSpeed = 3.6*hypot(U.x(1,peakSample),U.x(2,peakSample));
peakSlip = max(slip,[],2).';
peakSlip(~isfinite(peakSlip)) = NaN;
above35 = slip(:,1:end-1)>0.35;
durationByWheel = sum(dt.*above35,2).';
duration35 = sum(dt.*any(above35,1));
duration40 = sum(dt.*any(slip(:,1:end-1)>p.absGuardSlip,1));

trigger = U.corridorTrigger;
assert(isequal(trigger.Sample,[U.diagnostics.sample].') && all(diff(double(trigger.Active))>=0), ...
    'Invalid corridor activation trace.');
observed = ~isnan(trigger.ProposalClearance_m) | ~trigger.Active;
assert(all(trigger.ProposalClearance_m(observed & ~trigger.Active)>R.options.corridorTrigger), ...
    'An inactive plan was below the trigger.');
activationSpeed = NaN;
maxSlack = 0;
assert(any(trigger.Active)==isfinite(U.CorridorActivationTime_s), 'Missing corridor activation time.');
if any(trigger.Active)
    first = find(trigger.Active,1);
    sample = trigger.Sample(first);
    assert(U.t(sample)==U.CorridorActivationTime_s && ...
        ~(trigger.ProposalClearance_m(first)>R.options.corridorTrigger), 'Unexpected corridor trigger.');
    activationSpeed = 3.6*hypot(U.x(1,sample),U.x(2,sample));
    steps = eclassCorridorDiagnostics(R,trigger.Active);
    maxSlack = max(steps.SelectedSlack_m);
end
values = [R.summary.InitialSpeed_kmh,R.summary.InitialYaw_degps,R.summary.FrontCommand_deg, ...
    stopDistance,exitDistance,exitTime,clearance, ...
    rad2deg(max(abs(U.x(3,:)-R.road.curvature*U.x(1,:)))),peak,peakSpeed, ...
    duration35,duration40,peakSlip,durationByWheel,double(any(trigger.Active)), ...
    U.CorridorActivationTime_s,activationSpeed,nnz(trigger.Active),maxSlack,nnz(~U.solver.Accepted), ...
    numel(U.diagnostics),U.HandoverTime_s];
if fullSpeed
    values = [values,row.LateralRmse_m,row.MaxAbsEy_m,row.PeakActiveSlipBelow12, ...
        row.TimeSlipAbove040Below12_s,row.PeakActiveSlipOverall,row.TimeSlipAbove040Overall_s, ...
        row.LastNmpcSpeed_kmh,R.summary.CorridorOver_m];
end
end

function renderMaps(maps,outputRoot,completed,total,speed_kmh)
fig = figure('Visible','off','Color','white','Position',[50 50 1470 880]);
cleanup = onCleanup(@()close(fig));
layout = tiledlayout(fig,2,3,'TileSpacing','compact','Padding','compact');
title(layout,sprintf('CarSim friction grid | %d km/h initial speed | %d/%d admitted cases simulated', ...
    speed_kmh,completed,total));
names = {'StopDistance_m','MinBodyClearance_m','PeakSlip','TimeAnyWheelAbove035_s', ...
    'CorridorActivated','Status'};
labels = {'Effective stop distance (m)','Minimum clearance (m)','Peak braking slip', ...
    'Time above 0.35 slip (s)','Corridor constraint','Outcome'};
levels = maps.Levels;
statuses = ["ValidStop","CorridorExit","Timeout","PreBrakeCondition","SimulationError","Pending","LateralForceLimit"];
for k = 1:numel(names)
    ax = nexttile(layout);
    value = maps.(names{k});
    if k==6
        [~,value] = ismember(value,statuses);
    end
    imagesc(ax,levels,levels,value.','AlphaData',isfinite(value.'));
    axis(ax,'xy','square');
    set(ax,'Color',[0.90 0.90 0.90],'XTick',levels,'YTick',levels,'FontSize',9);
    xlabel(ax,'Left-side \mu');
    ylabel(ax,'Right-side \mu');
    title(ax,labels{k});
    bar = colorbar(ax);
    if k==5
        colormap(ax,[0.72 0.82 0.89;0.80 0.32 0.16]);
        clim(ax,[-0.5 1.5]);
        set(bar,'Ticks',[0 1],'TickLabels',{'Inactive','Activated'});
    elseif k==6
        colormap(ax,[0.23 0.62 0.43;0.80 0.28 0.20;0.88 0.63 0.20; ...
            0.60 0.37 0.67;0.27 0.40 0.56;0.82 0.82 0.82;0.34 0.28 0.24]);
        clim(ax,[0.5 numel(statuses)+0.5]);
        set(bar,'Ticks',1:numel(statuses),'TickLabels', ...
            {'Valid stop','Exit','Timeout','Invalid start','Error','Pending','Lateral limit'});
    else
        colormap(ax,parula(256));
        hold(ax,'on');
        [L,H] = find(maps.Status=="CorridorExit");
        plot(ax,levels(L),levels(H),'kx','LineWidth',1.25,'MarkerSize',9);
    end
end
exportgraphics(layout,fullfile(outputRoot,'eclassMuGridMaps.png'),'Resolution',180);
end
