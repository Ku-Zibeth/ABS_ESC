function summary = summarizeEclassCarSim(outputRoot)
%SUMMARIZEECLASSCARSIM Validate paired CarSim runs and report valid stop distances.
arguments
    outputRoot (1,1) string = fullfile(fileparts(mfilename('fullpath')), 'results', 'carsim_validation')
end
cases = ["strong_split","uniform_high"];
modes = ["ABS","ABS+DYC","NMPC"];
rows = cell(numel(cases),numel(modes));
p = eclass7DoFParameters();
[~, opt] = eclassSplitMuScenario();
for i = 1:numel(cases)
    initial = [];
    front = NaN;
    for j = 1:numel(modes)
        file = fullfile(outputRoot,cases(i),replace(modes(j),'+','_'),'eclassCarSimResult.mat');
        data = load(file,'result');
        R = data.result;
        x = R.run.x;
        if j == 1
            initial = R.run.signals(:,1);
            front = R.summary.FrontCommand_deg;
        end
        assert(norm(R.run.signals(:,1)-initial,inf)<1e-6 && abs(R.summary.FrontCommand_deg-front)<1e-8, ...
            'Starting conditions differ in %s.',cases(i));
        assert(abs(R.nativeStep-0.0005)<1e-9 && R.options.sampleTime==opt.sampleTime && ...
            R.options.plantSubsteps==opt.plantSubsteps && isequal(R.options.blockLengths,opt.blockLengths), ...
            'Timing differs from the specified setup.');
        assert(all(R.run.signals(35:42,:) >= min(R.road.muLeft,R.road.muRight)-1e-8 & ...
            R.run.signals(35:42,:) <= max(R.road.muLeft,R.road.muRight)+1e-8,'all'), ...
            'CarSim received unexpected road friction.');
        steps = diff(R.run.t);
        delta = diff(x(11:15,:),1,2);
        assert(all(steps>0) && all(abs(delta(1,:)) <= p.rearRate*steps+1e-7) && ...
            all(delta(2:5,:) >= -p.brakeRateDown*steps-1e-6 & ...
                delta(2:5,:) <= p.brakeRateUp*steps+1e-6,'all'),'Actuator slew limit violated.');
        event = eclassStopOutcome(R.run,R.road,R.options,p);
        assert(R.summary.ComparableStop==event.comparable && ...
            isequaln(R.summary.ComparableDistance_m,event.distance),'Invalid stop-distance classification.');
        rows{i,j} = R.summary;
    end
end
ordered = reshape(rows.',[],1);
summary = vertcat(ordered{:});
save(fullfile(outputRoot,'eclassCarSimSummary.mat'),'summary');
disp(summary(:,{'Case','Mode','ComparableStop','ComparableDistance_m','DistanceAtExit_m', ...
    'CorridorOver_m','MaxAbsEy_m','PeakSlipAbsActive','TimeSlipAbove040_s'}));
drawSummary(summary,modes,outputRoot);
end

function drawSummary(summary,modes,outputRoot)
fig = figure('Visible','off','Color','white','Position',[80 80 1000 670],'PaperPositionMode','auto');
cleanup = onCleanup(@() close(fig));
layout = tiledlayout(fig,2,2,'TileSpacing','compact','Padding','loose');
title(layout,'CarSim E-Class closed-loop braking in a 150 m left turn');
colors = [0.38 0.44 0.56; 0.10 0.43 0.68; 0.81 0.31 0.12];
metric = {'ComparableDistance_m','MaxAbsEy_m','CorridorOver_m','PeakSlipAbsActive'};
ylabels = {'Valid distance to 1 km/h (m)','Peak lateral error (m)', ...
    'Maximum body excursion (m)','Peak wheel slip while ABS is active'};
for i = 1:numel(metric)
    ax = nexttile(layout);
    values = reshape(summary.(metric{i}),numel(modes),[]).';
    h = bar(ax,values,'grouped');
    for j = 1:numel(modes)
        h(j).FaceColor = colors(j,:); h(j).EdgeColor = 'none'; h(j).DisplayName = modes(j);
    end
    xticks(ax,[1 2]); xticklabels(ax,{'0.20 / 1.00','0.85 / 0.85'});
    ylabel(ax,ylabels{i}); grid(ax,'on'); ax.GridAlpha = 0.15;
    if i >= 3, xlabel(ax,'Left / right road friction'); end
    if i == 1
        hold(ax,'on');
        limit = ylim(ax);
        for j = 1:numel(modes)
            invalid = isnan(values(:,j));
            if any(invalid)
                plot(ax,h(j).XEndPoints(invalid),repmat(limit(1)+0.025*diff(limit),1,nnz(invalid)), ...
                    'x','Color',colors(j,:),'LineWidth',1.6,'MarkerSize',7,'HandleVisibility','off');
            end
        end
        title(ax,'X indicates an invalid stop','FontWeight','normal');
        legend(ax,'Location','northeast','Box','off');
    elseif i == 4
        yline(ax,0.40,'--','Guard threshold','LabelHorizontalAlignment','center','Color',[0.32 0.32 0.32]);
    end
end
print(fig,fullfile(outputRoot,'eclassCarSimComparison.png'),'-dpng','-r160');
end
