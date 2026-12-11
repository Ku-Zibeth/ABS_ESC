function summary = summarizeEclassFullSpeedPilot(outputRoot,referenceRoot)
%SUMMARIZEECLASSFULLSPEEDPILOT Compare all-speed NMPC with the frozen expert.
arguments
    outputRoot (1,1) string = fullfile(fileparts(mfilename('fullpath')), ...
        'results','carsim_nmpc_full_speed_pilot')
    referenceRoot (1,1) string = fullfile(fileparts(mfilename('fullpath')), ...
        'results','carsim_mu_grid_v50_expert')
end
ids = ["muL_020_muR_020_v_050";"muL_080_muR_080_v_050"; ...
       "muL_020_muR_100_v_050";"muL_100_muR_020_v_050"];
variant = "wheel_corridor_triggered_repair_feedback_handover";
roots = [referenceRoot,outputRoot];
folders = ["NMPC_"+variant,"NMPC_full_speed_"+variant];
policies = ["Handover12","FullSpeed"];
p = eclass7DoFParameters();
rows = cell(numel(ids),numel(policies));
traces = rows;
for k = 1:numel(ids)
    for j = 1:numel(policies)
        source = load(fullfile(roots(j),ids(k),folders(j),'eclassCarSimResult.mat'),'result');
        R = source.result;
        if j==1
            reference = R;
        else
            assert(isequal(R.road,reference.road) && ...
                max(abs(R.run.signals(:,1)-reference.run.signals(:,1)))<1e-6 && ...
                abs(R.summary.FrontCommand_deg-reference.summary.FrontCommand_deg)<1e-8, ...
                'Unmatched initial condition for %s.',ids(k));
        end
        assert(R.summary.Case==ids(k) && R.run.mode=="NMPC" && ...
            R.options.initialSpeed*3.6==50 && R.options.lowSpeedHandover*3.6==12*(j==1), ...
            'Unexpected controller settings for %s.',ids(k));
        [rows{k,j},traces{k,j}] = eclassFullSpeedRunMetrics(R,policies(j),p);
    end
end
summary = sortrows(vertcat(rows{:}),{'Case','HandoverSetting_kmh'},{'ascend','descend'});
writetable(summary,fullfile(outputRoot,'eclassFullSpeedPilotSummary.csv'));
render(ids,traces,outputRoot);
disp(summary(:,{'Case','Policy','Outcome','StopDistance_m','MinRectClearance_m','FirstExitSpeed_kmh', ...
    'Time12ToStop_s','Distance12ToStop_m','PeakActiveSlipBelow12','LastNmpcSpeed_kmh'}));
end

function render(ids,traces,outputRoot)
f = figure('Visible','off','Color','white','Position',[65 65 1350 950]);
cleanup = onCleanup(@()close(f));
layout = tiledlayout(f,numel(ids),3,'TileSpacing','compact','Padding','compact');
names = ["Speed_kmh","Clearance_m","BrakeTorque_Nm"];
labels = ["Speed (km/h)","Rectangular clearance (m)","Total measured brake torque (Nm)"];
colors = [0.16 0.37 0.66;0.79 0.31 0.16];
for k = 1:numel(ids)
    for j = 1:numel(names)
        ax = nexttile(layout);
        hold(ax,'on');
        for m = 1:2
            Z = traces{k,m};
            plot(ax,Z.Time_s,Z.(names(j)),'Color',colors(m,:),'LineWidth',1.3);
        end
        if j==1
            yline(ax,12,'k:','HandleVisibility','off');
            title(ax,strrep(ids(k),"_"," "));
        elseif j==2
            yline(ax,0,'k:','HandleVisibility','off');
        end
        grid(ax,'on');
        ylabel(ax,labels(j));
        if k==numel(ids), xlabel(ax,'Time since brake onset (s)'); end
    end
end
key = legend(ax,{'12 km/h handover','Full-speed NMPC'},'Orientation','horizontal','Box','off');
key.Layout.Tile = 'south';
title(layout,'Full-speed NMPC pilot | matched 50 km/h CarSim cases');
exportgraphics(f,fullfile(outputRoot,'eclassFullSpeedPilot.png'),'Resolution',140);
end
