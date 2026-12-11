function screen = screenEclassHighSpeedMuGrid(speed_kmh, outputRoot)
%SCREENECLASSHIGHSPEEDMUGRID Screen steady lateral support and the CarSim entry test.
arguments
    speed_kmh (1,1) double {mustBeMember(speed_kmh,[60,70])}
    outputRoot (1,1) string = fullfile(fileparts(mfilename('fullpath')), ...
        'results','carsim_mu_grid_v60_v70_full_speed')
end
project = fileparts(fileparts(mfilename('fullpath')));
tire = readtable(fullfile(project,'EclassTireSweep.csv'));
[group,mu] = findgroups(tire.mu_road);
peak = splitapply(@max,hypot(tire.Fx_carsim_N,tire.Fy_carsim_N)./tire.Fz_N,group);
[road,~] = eclassSplitMuScenario();
p = eclass7DoFParameters();
demand = (speed_kmh/3.6)^2*abs(road.curvature)/p.gravity;
entryRoot = fullfile(outputRoot,'entry_check');
rows = cell(81,1);
index = 0;
for left = 20:10:100
    for right = 20:10:100
        index = index+1;
        id = compose("muL_%03d_muR_%03d_v_%03d",left,right,speed_kmh);
        leftPeak = peak(mu==left/100);
        rightPeak = peak(mu==right/100);
        % The outside carries at least half the normal load on the flat left bend.
        % Allow the largest available force ratio over all sampled loads.
        ceiling = max(rightPeak,(leftPeak+rightPeak)/2);
        outerShare = 0.5 + demand*p.cgHeight/mean(p.track);
        transferred = (1-outerShare)*leftPeak + outerShare*rightPeak;
        if demand>ceiling
            status = "LateralForceLimit";
            entry = table(id,speed_kmh,left/100,right/100,NaN,NaN,NaN,NaN,NaN,false, ...
                'VariableNames',{'Case','NominalSpeed_kmh','MuLeft','MuRight','InitialSpeed_kmh', ...
                'InitialYaw_degps','TargetYaw_degps','FrontCommand_deg','LoadWeightedMu','EntryPassed'});
        else
            cache = fullfile(entryRoot,id,'pre_brake','eclassEntryCheck.mat');
            if isfile(cache)
                D = load(cache,'entry');
                entry = D.entry;
            else
                entry = runEclassCarSim(id,'NMPC',entryRoot,0,'EntryCheckOnly',true);
                temporary = tempname(fileparts(cache))+".mat";
                save(temporary,'entry');
                movefile(temporary,cache,'f');
            end
            assert(entry.Case==id && abs(entry.NominalSpeed_kmh-speed_kmh)<1e-10, ...
                'Mismatched entry cache for %s.',id);
            status = "EntryPassed";
            if ~entry.EntryPassed, status = "PreBrakeCondition"; end
        end
        entry.RequiredLateralAcceleration_g = demand;
        entry.PeakForceCeiling_g = ceiling;
        entry.LoadTransferCapacityEstimate_g = transferred;
        entry.ScreenStatus = status;
        rows{index} = entry;
        fprintf('%s %s\n',id,status);
    end
end
screen = vertcat(rows{:});
writetable(screen,fullfile(outputRoot,compose("eclassEntryFeasibility_%03d.csv",speed_kmh)));
disp(groupcounts(screen,'ScreenStatus'));
end
