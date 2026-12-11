function [rates, pairs] = summarizeEclassAdaptiveMuGrid(outputRoot, baselineRoot, speeds)
%SUMMARIZEECLASSADAPTIVEMUGRID Compare matched full-speed grid outcomes.
arguments
    outputRoot (1,1) string = fullfile(fileparts(mfilename('fullpath')), ...
        'results','carsim_mu_grid_v60_v70_yaw_adaptive')
    baselineRoot (1,1) string = fullfile(fileparts(mfilename('fullpath')), ...
        'results','carsim_mu_grid_v60_v70_full_speed')
    speeds (1,:) double {mustBeMember(speeds,[50,60,70])} = [60,70]
end

rows = cell(numel(speeds),1);
counts = cell(numel(speeds),1);
for k = 1:numel(speeds)
    speed = speeds(k);
    folder = "";
    if speed~=50, folder = compose("v%03d",speed); end
    base = readGrid(baselineRoot,folder);
    adaptive = readGrid(outputRoot,folder);
    [matched,order] = ismember(base.Case,adaptive.Case);
    assert(height(base)==81 && height(adaptive)==81 && all(matched) && numel(unique(order))==81, ...
        'The %d km/h grids do not contain the same 81 cases.',speed);
    adaptive = adaptive(order,:);
    key = {'Case','MuLeft','MuRight'};
    if speed~=50, key = [key,{'NominalSpeed_kmh','EntryScreen'}]; end
    assert(isequal(base(:,key),adaptive(:,key)) && all(endsWith(base.Case,compose("_v_%03d",speed))), ...
        'The %d km/h grid entry screens or friction levels differ.',speed);
    eligible = true(height(base),1);
    if speed~=50, eligible = base.EntryScreen=="EntryPassed"; end
    assert(nnz(eligible)==81-2*(speed==70), ...
        'Unexpected number of admitted cases at %d km/h.',speed);
    base = base(eligible,:);
    adaptive = adaptive(eligible,:);
    basePass = base.Status=="ValidStop";
    adaptivePass = adaptive.Status=="ValidStop";
    baselineExitRecovered = base.Status=="CorridorExit" & adaptivePass;
    regressedToExit = basePass & adaptive.Status=="CorridorExit";
    scored = ["ValidStop","CorridorExit","Timeout"];
    adaptiveScored = ismember(adaptive.Status,scored);
    paired = adaptiveScored & ismember(base.Status,scored);
    entry = {'InitialSpeed_kmh','InitialYaw_degps','FrontCommand_deg'};
    assert(all(abs(base{paired,entry}-adaptive{paired,entry})<1e-8,'all'), ...
        'The %d km/h paired cases have different pre-brake conditions.',speed);
    n = height(base);
    rows{k} = table(base.Case,repmat(speed,n,1),base.MuLeft,base.MuRight, ...
        base.Status,adaptive.Status,baselineExitRecovered,regressedToExit, ...
        base.StopDistance_m,adaptive.StopDistance_m,adaptive.StopDistance_m-base.StopDistance_m, ...
        base.MinBodyClearance_m,adaptive.MinBodyClearance_m,adaptive.FirstExitTime_s, ...
        'VariableNames',{'Case','NominalSpeed_kmh','MuLeft','MuRight','BaselineStatus','AdaptiveStatus', ...
        'BaselineExitRecovered','RegressedToExit','BaselineStop_m','AdaptiveStop_m','StopDelta_m', ...
        'BaselineClearance_m','AdaptiveClearance_m','AdaptiveFirstExitTime_s'});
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
