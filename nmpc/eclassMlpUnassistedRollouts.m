function archive = eclassMlpUnassistedRollouts(daggerRoot,studentId)
%ECLASSMLPUNASSISTEDROLLOUTS Locate archived runs on which the guard never acted.
p = eclass7DoFParameters();
plan = eclassMlpDaggerCases();
ids = plan.Case(plan.Split=="Collect");
paths = strings(size(ids));
for k = 1:numel(ids)
    file = fullfile(daggerRoot,'collection',ids(k),"MLP_"+studentId+"_collect",'eclassCarSimResult.mat');
    if ~isfile(file), continue; end
    d = load(file,'result');
    R = d.result;
    U = R.run;
    S = U.mlpSupervisor;
    assert(R.studentModelId==studentId && R.mlpExperiment=="collect" && R.summary.Case==ids(k), ...
        'Unexpected archived collection run %s.',ids(k));
    % The extra preview calculation had no effect on the applied commands
    % or the expert queries. Also require that an exit could not truncate it.
    if isnan(U.MlpFallbackTime_s) && ~any(S.TeacherActuated) && ...
            isequal(S.Sample,U.inference.Sample) && ...
            all(isfinite(S.PreviewClearance_m) & S.PreviewClearance_m>R.options.mlpClearanceTrigger) && ...
            all(eclassRectClearance(U.x,R.road,p)>=0)
        paths(k) = file;
    end
end
archive = table(ids(paths~=""),paths(paths~=""),'VariableNames',{'Case','File'});
end
