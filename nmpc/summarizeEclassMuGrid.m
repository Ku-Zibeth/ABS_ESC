function [summary, maps] = summarizeEclassMuGrid(outputRoot, finalize, experiment)
%SUMMARIZEECLASSMUGRID Aggregate the 50 km/h CarSim friction experiment.
arguments
    outputRoot (1,1) string = fullfile(fileparts(mfilename('fullpath')), 'results', 'carsim_mu_grid_v50')
    finalize (1,1) logical = false
    experiment (1,1) string {mustBeMember(experiment,["baseline","repair_feedback_handover"])} = "baseline"
end

modeDirectory = "NMPC_wheel_corridor_triggered";
expert = experiment=="repair_feedback_handover";
if expert
    modeDirectory = modeDirectory+"_"+experiment;
end
levels = (2:10)/10;
[left,right] = ndgrid(levels);
ids = compose("muL_%03d_muR_%03d_v_050",round(100*left(:)),round(100*right(:)));
summary = table(ids,left(:),right(:),'VariableNames',{'Case','MuLeft','MuRight'});
n = height(summary);
summary.Status = repmat("Pending",n,1);
metrics = {'InitialSpeed_kmh','InitialYaw_degps','FrontCommand_deg','StopDistance_m', ...
    'FirstExitDistance_m','FirstExitTime_s','MinBodyClearance_m','PeakYawError_degps', ...
    'PeakSlip','PeakSlipSpeed_kmh','TimeAnyWheelAbove035_s','TimeAnyWheelAbove040_s', ...
    'PeakSlip_FL','PeakSlip_FR','PeakSlip_RL','PeakSlip_RR', ...
    'TimeAbove035_FL_s','TimeAbove035_FR_s','TimeAbove035_RL_s','TimeAbove035_RR_s', ...
    'CorridorActivated','ActivationTime_s','ActivationSpeed_kmh','ActiveSolves', ...
    'MaxSelectedSlack_m','RejectedSolves','DecisionSamples','HandoverTime_s'};
summary = [summary,array2table(nan(n,numel(metrics)),'VariableNames',metrics)];
summary.PeakSlipWheel = strings(n,1);
progressFile = fullfile(outputRoot,'gridProgress.json');
progress = struct('failed',struct());
if isfile(progressFile)
    progress = jsondecode(fileread(progressFile));
end
p = eclass7DoFParameters();
for k = 1:n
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
        R.run.mode=="NMPC" && R.options.initialSpeed*3.6==50 && R.road.curvature==1/150 && ...
        R.options.lowSpeedHandover*3.6==12 && R.options.corridorTrigger==0.08 && ...
        R.options.corridorReserve==0.05 && R.options.predictionSubsteps==3, ...
        'Unexpected settings in grid case %s.',ids(k));
    assert(isfield(R.options,'repairCorridorSlack')==expert && ...
        isfield(R.options,'selectByClearance')==expert && isfield(R.options,'handoverClearance')==expert, ...
        'Unexpected controller in grid case %s.',ids(k));
    if expert
        assert(R.options.repairCorridorSlack && R.options.selectByClearance && ...
            R.options.handoverClearance==0.10,'Unexpected expert settings in grid case %s.',ids(k));
    end
    [values,status,peakWheel] = summarizeCase(R,p);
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
completed = nnz(~ismember(summary.Status,["Pending","SimulationError","PreBrakeCondition"]));
fprintf('CarSim grid results: %d/%d complete, %d valid stops, %d corridor exits, %d timeouts.\n', ...
    completed,n,nnz(summary.Status=="ValidStop"),nnz(summary.Status=="CorridorExit"),nnz(summary.Status=="Timeout"));
if finalize
    renderMaps(maps,outputRoot,completed,n);
end
end

function [values,status,peakWheel] = summarizeCase(R,p)
[row,~] = eclassCarSimDiagnostics(R,p);
U = R.run;
outcome = eclassStopOutcome(U,R.road,R.options,p);
assert(isequaln(outcome.distance,R.summary.ComparableDistance_m), 'Stop classification mismatch.');
status = "Timeout";
if outcome.comparable
    status = "ValidStop";
elseif isfinite(outcome.timeAtExit)
    status = "CorridorExit";
end

steer = deg2rad(U.signals(15:18,:));
wheelSpeed = cos(steer).*(U.x(1,:)-p.yWheel.*U.x(3,:)) + ...
    sin(steer).*(U.x(2,:)+p.xWheel.*U.x(3,:));
slip = -U.signals(19:22,:);
inside = U.t<=outcome.timeAtExit | isnan(outcome.timeAtExit);
slip(~(wheelSpeed>p.absMinSpeed & inside)) = -Inf;
dt = diff(U.t);
if isfinite(outcome.timeAtExit)
    dt = max(0,min(U.t(2:end),outcome.timeAtExit)-U.t(1:end-1));
end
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
peakWheel = row.PeakWheel;
values = [R.summary.InitialSpeed_kmh,R.summary.InitialYaw_degps,R.summary.FrontCommand_deg, ...
    row.StopDistance_m,row.DistanceAtExit_m,outcome.timeAtExit,row.MinBodyClearance_m, ...
    rad2deg(max(abs(U.x(3,:)-R.road.curvature*U.x(1,:)))),row.PeakSlip,row.PeakSlipSpeed_kmh, ...
    duration35,duration40,peakSlip,durationByWheel,double(any(trigger.Active)), ...
    U.CorridorActivationTime_s,activationSpeed,nnz(trigger.Active),maxSlack,nnz(~U.solver.Accepted), ...
    numel(U.diagnostics),U.HandoverTime_s];
end

function renderMaps(maps,outputRoot,completed,total)
fig = figure('Visible','off','Color','white','Position',[50 50 1470 880]);
cleanup = onCleanup(@()close(fig));
layout = tiledlayout(fig,2,3,'TileSpacing','compact','Padding','compact');
title(layout,sprintf('CarSim friction grid | 50 km/h initial speed | %d/%d simulated',completed,total));
names = {'StopDistance_m','MinBodyClearance_m','PeakSlip','TimeAnyWheelAbove035_s', ...
    'CorridorActivated','Status'};
labels = {'Effective stop distance (m)','Minimum clearance (m)','Peak braking slip', ...
    'Time above 0.35 slip (s)','Corridor constraint','Outcome'};
levels = maps.Levels;
statuses = ["ValidStop","CorridorExit","Timeout","PreBrakeCondition","SimulationError","Pending"];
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
            0.60 0.37 0.67;0.27 0.40 0.56;0.82 0.82 0.82]);
        clim(ax,[0.5 6.5]);
        set(bar,'Ticks',1:6,'TickLabels',{'Valid stop','Exit','Timeout','Invalid start','Error','Pending'});
    else
        colormap(ax,parula(256));
        hold(ax,'on');
        [L,H] = find(maps.Status=="CorridorExit");
        plot(ax,levels(L),levels(H),'kx','LineWidth',1.25,'MarkerSize',9);
    end
end
exportgraphics(layout,fullfile(outputRoot,'eclassMuGridMaps.png'),'Resolution',180);
end
