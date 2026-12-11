function [events, trace] = diagnoseEclassMlpS3(outputRoot)
%DIAGNOSEECLASSMLPS3 Compare command and state histories at the two S3 exits.
arguments
    outputRoot (1,1) string = fullfile(fileparts(mfilename('fullpath')), ...
        'results','carsim_mlp_v50_dagger_ablation')
end
p = eclass7DoFParameters();
ids = ["muL_020_muR_090_v_050";"muL_021_muR_093_v_050"];
s2 = load(fullfile(outputRoot,'S2','eclassMlpModel.mat'),'model');
s3 = load(fullfile(outputRoot,'S3','eclassMlpModel.mat'),'model');
rows = cell(numel(ids),1);
traceRows = rows;
for k = 1:numel(ids)
    id = ids(k);
    A = readRun(outputRoot,"S2",id,s2.model);
    B = readRun(outputRoot,"S3",id,s3.model);
    assert(isequal(A.road,B.road) && isequal(A.run.signals(:,1),B.run.signals(:,1)) && ...
        A.summary.FrontCommand_deg==B.summary.FrontCommand_deg, 'Initial conditions differ in %s.',id);
    [outcomeA,~,minA] = eclassRectStopOutcome(A,p);
    [outcomeB,~,minB,exitTime] = eclassRectStopOutcome(B,p);
    assert(outcomeA=="ValidStop" && outcomeB=="CorridorExit",'Expected an S2 to S3 regression in %s.',id);
    sharedTime = A.run.t(A.run.t<=min(B.run.t(end),exitTime));
    time = unique([sharedTime, exitTime]);
    front = deg2rad(B.summary.FrontCommand_deg);
    D2 = measurements(A,time,p);
    D3 = measurements(B,time,p);
    gap = D2.Clearance_m-D3.Clearance_m;
    separation = firstCrossing(time,gap-0.05);
    t2 = A.run.HandoverTime_s;
    t3 = B.run.HandoverTime_s;
    ctrlTime = (0:floor(exitTime/B.options.sampleTime))*B.options.sampleTime;
    ctrlTime = ctrlTime(ctrlTime<min([t2,t3,Inf],[],'omitnan'));
    X2 = interp1(A.run.t,A.run.x.',ctrlTime).';
    X3 = interp1(B.run.t,B.run.x.',ctrlTime).';
    F2 = eclassMlpFeatures(X2,front,A.road);
    F3 = eclassMlpFeatures(X3,front,B.road);
    C22 = eclassMlpPredict(s2.model,F2);
    C32 = eclassMlpPredict(s3.model,F2);
    C23 = eclassMlpPredict(s2.model,F3);
    C33 = eclassMlpPredict(s3.model,F3);
    assert(max(abs(C22-interp1(A.run.t,A.run.requested.',ctrlTime).'),[],'all')<1e-7 && ...
        max(abs(C33-interp1(B.run.t,B.run.requested.',ctrlTime).'),[],'all')<1e-7, ...
        'The archived requests differ from model inference in %s.',id);
    E2 = C32-C22;
    E3 = C33-C23;
    % Same-state differences separate policy effects from the diverged rollouts.
    untilGap = ctrlTime<=separation;
    rows{k} = table(id,separation,exitTime,t2,t3,minA,minB, ...
        D2.Ey_m(end),D3.Ey_m(end),D2.Heading_deg(end),D3.Heading_deg(end), ...
        interp1(time,D2.Clearance_m,t2),interp1(time,D3.Clearance_m,t2), ...
        rad2deg(mean(E2(1,untilGap))),rad2deg(mean(E3(1,untilGap))), ...
        mean(torqueDifference(E2(2:5,untilGap))),mean(torqueDifference(E3(2:5,untilGap))), ...
        'VariableNames',{'Case','ClearanceGap5cm_s','S3Exit_s','S2Handover_s','S3Handover_s', ...
        'S2MinClearance_m','S3MinClearance_m','S2EyAtExit_m','S3EyAtExit_m', ...
        'S2HeadingAtExit_deg','S3HeadingAtExit_deg','S2ClearanceAtS2Handover_m','S3ClearanceAtS2Handover_m', ...
        'PreGapRearPolicyDeltaOnS2_deg','PreGapRearPolicyDeltaOnS3_deg', ...
        'PreGapTorquePolicyDeltaOnS2_Nm','PreGapTorquePolicyDeltaOnS3_Nm'});
    traceRows{k} = [table(repmat(id,numel(time),1),time.','VariableNames',{'Case','Time_s'}), ...
        addPolicyPrefix(D2,"S2"),addPolicyPrefix(D3,"S3"), ...
        table(interp1(ctrlTime,rad2deg(E2(1,:)),time).',interp1(ctrlTime,rad2deg(E3(1,:)),time).', ...
        interp1(ctrlTime,torqueDifference(E2(2:5,:)),time).',interp1(ctrlTime,torqueDifference(E3(2:5,:)),time).', ...
        'VariableNames',{'RearPolicyDeltaOnS2_deg','RearPolicyDeltaOnS3_deg', ...
        'TorquePolicyDeltaOnS2_Nm','TorquePolicyDeltaOnS3_Nm'})];
end
events = vertcat(rows{:});
trace = vertcat(traceRows{:});
folder = fullfile(outputRoot,'s3_failure_diagnostic');
if ~isfolder(folder), mkdir(folder); end
writetable(events,fullfile(folder,'events.csv'));
writetable(trace,fullfile(folder,'traces.csv'));
render(events,trace,folder);
disp(events);
end

function R = readRun(root,policy,id,model)
data = load(fullfile(root,policy,id,"MLP_"+model.id,'eclassCarSimResult.mat'),'result');
R = data.result;
assert(R.mlpExperiment=="plain" && R.studentModelId==model.id && R.summary.Case==id, ...
    'Unmatched pure MLP result in %s.',id);
end

function D = measurements(R,time,p)
U = R.run;
x = interp1(U.t,U.x.',time).';
d = interp1(U.t,U.signals.',time).';
command = interp1(U.t,U.requested.',time,'previous').';
steer = deg2rad(d(15:18,:));
longYaw = sum((p.xWheel.*sin(steer)-p.yWheel.*cos(steer)).*d(47:50,:),1);
latYaw = sum((p.xWheel.*cos(steer)+p.yWheel.*sin(steer)).*d(51:54,:),1);
wheelSpeed = cos(steer).*(x(1,:)-p.yWheel.*x(3,:))+sin(steer).*(x(2,:)+p.xWheel.*x(3,:));
slip = max(-d(19:22,:),0);
slip(wheelSpeed<=p.absMinSpeed) = NaN;
D = table(eclassRectClearance(x,R.road,p).',x(9,:).',rad2deg(x(10,:)).', ...
    rad2deg(x(3,:)-R.road.curvature*x(1,:)).',hypot(x(1,:),x(2,:)).'*3.6, ...
    rad2deg(command(1,:)).',mean(d(17:18,:),1).', ...
    torqueDifference(command(2:5,:)).',sum(command(2:5,:),1).', ...
    longYaw.',latYaw.',max(slip,[],1,'omitnan').', ...
    'VariableNames',{'Clearance_m','Ey_m','Heading_deg','YawError_degps','Speed_kmh', ...
    'RearRequest_deg','RearMeasured_deg','RightMinusLeftBrakeRequest_Nm','TotalBrakeRequest_Nm', ...
    'LongitudinalTireYaw_Nm','LateralTireYaw_Nm','MaxBrakeSlipAboveAbsCutoff'});
end

function delta = torqueDifference(torque)
delta = torque(2,:)+torque(4,:)-torque(1,:)-torque(3,:);
end

function t = firstCrossing(time,value)
idx = find(value>=0,1);
assert(idx>1,'Expected the matched paths to separate after brake onset.');
t = interp1(value(idx-1:idx),time(idx-1:idx),0);
end

function D = addPolicyPrefix(D,policy)
D.Properties.VariableNames = cellstr(policy+"_"+string(D.Properties.VariableNames));
end

function render(events,trace,folder)
names = ["Clearance_m","Ey_m","YawError_degps","RearMeasured_deg","RightMinusLeftBrakeRequest_Nm","MaxBrakeSlipAboveAbsCutoff"];
labels = ["Rectangular clearance (m)","Lateral error (m)","Yaw-rate error (deg/s)", ...
    "Measured rear steer (deg)","Right minus left brake request (Nm)","Peak wheel slip above ABS cutoff"];
f = figure('Visible','off','Color','white','Position',[55 55 1350 1020]);
cleanup = onCleanup(@()close(f));
layout = tiledlayout(f,numel(names),height(events),'TileSpacing','compact','Padding','compact');
for j = 1:numel(names)
    for k = 1:height(events)
        ax = nexttile(layout);
        D = trace(trace.Case==events.Case(k),:);
        hold(ax,'on');
        plot(ax,D.Time_s,D.("S2_"+names(j)), 'Color',[0.14 0.38 0.65],'LineWidth',1.3,'DisplayName','S2');
        plot(ax,D.Time_s,D.("S3_"+names(j)), 'Color',[0.78 0.27 0.16],'LineWidth',1.3,'DisplayName','S3');
        xline(ax,events.ClearanceGap5cm_s(k),'k:','HandleVisibility','off');
        handover = [events.S2Handover_s(k),events.S3Handover_s(k)];
        for t = handover(isfinite(handover) & handover<events.S3Exit_s(k))
            xline(ax,t,'--','Color',[0.48 0.48 0.48],'HandleVisibility','off');
        end
        xlim(ax,[0,events.S3Exit_s(k)]);
        grid(ax,'on');
        ylabel(ax,labels(j));
        if j==1, title(ax,strrep(events.Case(k),"_"," ")); end
        if j==numel(names), xlabel(ax,'Time since brake onset (s)'); end
    end
end
key = legend(ax,'Orientation','horizontal','Box','off');
key.Layout.Tile = 'south';
title(layout,'S3 exits | 5 cm clearance gap (dotted) and ABS+DYC handovers (dashed)');
exportgraphics(f,fullfile(folder,'s3FailureTraces.png'),'Resolution',150);
end
