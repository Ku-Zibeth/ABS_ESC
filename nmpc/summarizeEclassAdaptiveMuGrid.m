function [rates, pairs] = summarizeEclassAdaptiveMuGrid(outputRoot, baselineRoot)
%SUMMARIZEECLASSADAPTIVEMUGRID Compare matched high-speed grid outcomes.
arguments
    outputRoot (1,1) string = fullfile(fileparts(mfilename('fullpath')), ...
        'results','carsim_mu_grid_v60_v70_yaw_adaptive')
    baselineRoot (1,1) string = fullfile(fileparts(mfilename('fullpath')), ...
        'results','carsim_mu_grid_v60_v70_full_speed')
end

rows = cell(2,1);
counts = cell(2,1);
speeds = [60,70];
expectedCases = [81,79];
for k = 1:2
    speed = speeds(k);
    folder = compose("v%03d",speed);
    base = readGrid(baselineRoot,folder);
    adaptive = readGrid(outputRoot,folder);
    [matched,order] = ismember(base.Case,adaptive.Case);
    assert(height(base)==81 && height(adaptive)==81 && all(matched) && numel(unique(order))==81, ...
        'The %d km/h grids do not contain the same 81 cases.',speed);
    adaptive = adaptive(order,:);
    assert(isequal(base(:,{'Case','NominalSpeed_kmh','MuLeft','MuRight','EntryScreen'}), ...
        adaptive(:,{'Case','NominalSpeed_kmh','MuLeft','MuRight','EntryScreen'})), ...
        'The %d km/h grid entry screens or friction levels differ.',speed);
    eligible = base.EntryScreen=="EntryPassed";
    assert(nnz(eligible)==expectedCases(k) && all(base.NominalSpeed_kmh==speed), ...
        'Unexpected number of admitted cases at %d km/h.',speed);
    base = base(eligible,:);
    adaptive = adaptive(eligible,:);
    basePass = base.Status=="ValidStop";
    adaptivePass = adaptive.Status=="ValidStop";
    baselineExitRecovered = base.Status=="CorridorExit" & adaptivePass;
    regressedToExit = basePass & adaptive.Status=="CorridorExit";
    adaptiveScored = ismember(adaptive.Status,["ValidStop","CorridorExit","Timeout"]);
    rows{k} = table(base.Case,base.NominalSpeed_kmh,base.MuLeft,base.MuRight, ...
        base.Status,adaptive.Status,baselineExitRecovered,regressedToExit, ...
        base.StopDistance_m,adaptive.StopDistance_m,adaptive.StopDistance_m-base.StopDistance_m, ...
        base.MinBodyClearance_m,adaptive.MinBodyClearance_m,adaptive.FirstExitTime_s, ...
        'VariableNames',{'Case','NominalSpeed_kmh','MuLeft','MuRight','BaselineStatus','AdaptiveStatus', ...
        'BaselineExitRecovered','RegressedToExit','BaselineStop_m','AdaptiveStop_m','StopDelta_m', ...
        'BaselineClearance_m','AdaptiveClearance_m','AdaptiveFirstExitTime_s'});
    n = height(base);
    counts{k} = table(speed,n,nnz(basePass),nnz(adaptivePass),100*nnz(basePass)/n,100*nnz(adaptivePass)/n, ...
        nnz(baselineExitRecovered),nnz(regressedToExit),nnz(adaptiveScored),nnz(~adaptiveScored), ...
        'VariableNames',{'NominalSpeed_kmh','Eligible','BaselinePassed','AdaptivePassed', ...
        'BaselinePass_pct','AdaptivePass_pct','BaselineExitsRecovered','RegressedToExit', ...
        'AdaptiveScored','AdaptiveUnscored'});
end
pairs = vertcat(rows{:});
rates = vertcat(counts{:});
writetable(pairs,fullfile(outputRoot,'eclassAdaptiveMuGridComparison.csv'));
writetable(rates,fullfile(outputRoot,'eclassAdaptiveMuGridPassRates.csv'));
disp(rates);
disp(pairs(pairs.RegressedToExit,{'Case','BaselineClearance_m','AdaptiveClearance_m','AdaptiveFirstExitTime_s'}));
end

function grid = readGrid(root,folder)
grid = readtable(fullfile(root,folder,'eclassMuGridSummary.csv'),'Delimiter',',','TextType','string');
end
