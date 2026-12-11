function [runs,pairs,wheels] = summarizeEclassFullSpeedSlipCost(outputRoot,candidateWeights,rerunBaseline)
%SUMMARIZEECLASSFULLSPEEDSLIPCOST Compare full-speed runs that change only slip weight.
arguments
    outputRoot (1,1) string = fullfile(fileparts(mfilename('fullpath')), ...
        'results','carsim_nmpc_full_speed_slip_cost')
    candidateWeights (1,:) double {mustBeFinite,mustBeNonnegative} = [6,3]
    rerunBaseline (1,1) logical = false
end
plan = readtable(fullfile(outputRoot,'eclassSlipCostPlan.csv'), ...
    'Delimiter',',','ReadVariableNames',true,'TextType','string');
variant = "NMPC_full_speed_wheel_corridor_triggered_repair_feedback_handover_guard340_grip";
rect = "_rect_rise0.35";
weights = [12,candidateWeights];
p = eclass7DoFParameters();
runRows = cell(height(plan),numel(weights));
pairRows = cell(height(plan),numel(weights)-1);
wheelRows = runRows;
for c = 1:height(plan)
    caseId = plan.Case(c);
    trigger = plan.CorridorTrigger_m(c);
    baseRoot = fullfile(outputRoot,'..','carsim_nmpc_full_speed_rect_rise');
    testRoot = outputRoot;
    mode = variant+rect;
    if trigger==0.10
        baseRoot = fullfile(outputRoot,'..','carsim_nmpc_full_speed_rect_rise_trigger');
        testRoot = fullfile(outputRoot,'trigger10');
        mode = variant+"_trigger0.1"+rect;
    end
    if rerunBaseline, baseRoot = testRoot; end
    baseline = loadResult(baseRoot,caseId,mode);
    for j = 1:numel(weights)
        R = baseline;
        if j>1
            R = loadResult(testRoot,caseId,mode+"_slipw"+string(weights(j)));
        end
        assert(R.summary.Case==caseId && R.options.weights.slip==weights(j) && ...
            R.options.lowSpeedHandover==0 && R.options.stopSpeed==1/3.6 && ...
            R.options.exactCorridorGeometry && R.options.corridorTrigger==trigger, ...
            'Wrong case or policy in %s at slip weight %g.',caseId,weights(j));
        options = R.options;
        options.weights.slip = baseline.options.weights.slip;
        reference = baseline.options;
        assert(isequaln(rmfield(options,'solver'),rmfield(reference,'solver')) && ...
            sameSolverSettings(options.solver,reference.solver) && isequal(R.road,baseline.road) && ...
            R.nativeStep==baseline.nativeStep && isequal(R.curveOrigin,baseline.curveOrigin) && ...
            isequal(R.run.signals(:,1),baseline.run.signals(:,1)), ...
            'Inputs differ beyond slip weight in %s.',caseId);
        [row,wheelRows{c,j}] = summarizeRun(R,weights(j),p);
        runRows{c,j} = row;
        if j>1, pairRows{c,j-1} = compareRows(runRows{c,1},row); end
    end
end
runs = vertcat(runRows{:});
pairs = vertcat(pairRows{:});
wheels = vertcat(wheelRows{:});
writetable(runs,fullfile(outputRoot,'eclassSlipCostRuns.csv'));
writetable(pairs,fullfile(outputRoot,'eclassSlipCostPaired.csv'));
writetable(wheels,fullfile(outputRoot,'eclassSlipCostWheels.csv'));
disp(pairs(:,{'Case','SlipCostWeight','BaselineOutcome','Outcome','DeltaStop_m', ...
    'DeltaClearance_m','DeltaPeakSlip','DeltaTimeAbove040_s'}));
end

function same = sameSolverSettings(A,B)
% Loaded optimizer handles differ in identity even when their settings match.
names = properties(A);
same = strcmp(class(A),class(B)) && isequal(names,properties(B)) && ...
    all(cellfun(@(name) isequaln(A.(name),B.(name)),names));
end

function R = loadResult(root,caseId,mode)
D = load(fullfile(root,caseId,mode,'eclassCarSimResult.mat'),'result');
R = D.result;
end

function [row,wheels] = summarizeRun(R,weight,p)
[full,trace] = eclassFullSpeedRunMetrics(R,"FullSpeed",p);
row = full(:,{'Case','MuLeft','MuRight','Outcome','StopDistance_m','MinRectClearance_m', ...
    'FirstExitTime_s','FirstExitSpeed_kmh','LateralRmse_m','PeakActiveSlipOverall', ...
    'TimeSlipAbove040Overall_s','PeakActiveSlipBelow12','TimeSlipAbove040Below12_s', ...
    'Distance12ToStop_m','HandoverTime_s','LastNmpcSpeed_kmh','NmpcMovesBelow12BeforeExit'});
row.SlipCostWeight = weight;
row.CorridorTrigger_m = R.options.corridorTrigger;
row.CorridorActivationTime_s = R.run.CorridorActivationTime_s;
row.TerminalSpeed_kmh = trace.Speed_kmh(end);
row.NmpcMoves = height(R.run.solver);
U = R.run;
speed = trace.Speed_kmh.';
beta = atan2(U.x(2,:),max(U.x(1,:),p.slipSpeedFloor));
yawError = U.x(3,:)-U.x(1,:).*R.road.curvature;
row.PeakAbsSideslipAbove3_deg = rad2deg(max(abs(beta(speed>3))));
row.PeakAbsYawError_degps = rad2deg(max(abs(yawError)));
row.DistanceBefore12_m = interp1(U.t,U.distance,full.Crossing12Time_s);
steer = deg2rad(U.signals(15:18,:));
vx = cos(steer).*(U.x(1,:)-p.yWheel.*U.x(3,:))+sin(steer).*(U.x(2,:)+p.xWheel.*U.x(3,:));
slip = -U.signals(19:22,:);
slip(vx<=p.absMinSpeed) = NaN;
dt = diff(U.t);
row.TimeGuardActive_s = sum(dt.*any(U.guard(:,1:end-1),1));
row.LongestAnyWheelAbove040_s = longestSpan(any(slip(:,1:end-1)>0.40,1),U.t);

wheel = ["FL";"FR";"RL";"RR"];
low = speed<=12;
wheels = [wheelBand(row,wheel,"Above12",slip,~low,U.t,speed); ...
          wheelBand(row,wheel,"AtOrBelow12",slip,low,U.t,speed)];
end

function T = wheelBand(row,wheel,band,slip,active,t,speed)
slip(:,~active) = NaN;
[peak,idx] = max(slip,[],2,'omitnan');
peakSpeed = reshape(speed(idx),[],1);
peakSpeed(isnan(peak)) = NaN;
above = slip(:,1:end-1)>0.40;
duration = sum(above.*diff(t),2);
T = table(repmat(row.Case,4,1),repmat(row.SlipCostWeight,4,1),repmat(band,4,1),wheel, ...
    peak,peakSpeed,duration,'VariableNames',{'Case','SlipCostWeight','VehicleSpeedBand','Wheel', ...
    'PeakActiveSlip','PeakSlipSpeed_kmh','TimeAbove040_s'});
end

function duration = longestSpan(mask,t)
edges = diff([false,mask,false]);
duration = max([0,t(edges==-1)-t(edges==1)]);
end

function pair = compareRows(B,R)
pair = table(R.Case,R.SlipCostWeight,R.CorridorTrigger_m,B.Outcome,R.Outcome, ...
    B.StopDistance_m,R.StopDistance_m,R.StopDistance_m-B.StopDistance_m, ...
    B.MinRectClearance_m,R.MinRectClearance_m,R.MinRectClearance_m-B.MinRectClearance_m, ...
    R.PeakActiveSlipOverall-B.PeakActiveSlipOverall, ...
    R.TimeSlipAbove040Overall_s-B.TimeSlipAbove040Overall_s, ...
    R.DistanceBefore12_m-B.DistanceBefore12_m,R.Distance12ToStop_m-B.Distance12ToStop_m, ...
    R.LateralRmse_m-B.LateralRmse_m,R.PeakAbsSideslipAbove3_deg-B.PeakAbsSideslipAbove3_deg, ...
    R.PeakAbsYawError_degps-B.PeakAbsYawError_degps, ...
    'VariableNames',{'Case','SlipCostWeight','CorridorTrigger_m','BaselineOutcome','Outcome', ...
    'BaselineStop_m','Stop_m','DeltaStop_m','BaselineClearance_m','Clearance_m','DeltaClearance_m', ...
    'DeltaPeakSlip','DeltaTimeAbove040_s','DeltaDistanceBefore12_m','DeltaDistance12ToStop_m', ...
    'DeltaLateralRmse_m','DeltaPeakSideslip_deg','DeltaPeakYawError_degps'});
end
