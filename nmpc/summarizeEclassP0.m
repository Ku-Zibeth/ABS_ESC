function [summary, comparison] = summarizeEclassP0(outputRoot)
%SUMMARIZEECLASSP0 Verify the matched CarSim runs and align prediction errors.
arguments
    outputRoot (1,1) string = fullfile(fileparts(mfilename('fullpath')), 'results', 'carsim_p0')
end

cases = ["uniform_high", "near_uniform_right_low"];
directories = ["NMPC", "NMPC_2WS"];
p = eclass7DoFParameters();
rows = cell(numel(directories), numel(cases));
for c = 1:numel(cases)
    for m = 1:numel(directories)
        source = load(fullfile(outputRoot,cases(c),directories(m),'eclassCarSimResult.mat'),'result');
        R = source.result;
        if m == 1
            reference = R;
        else
            assert(norm(R.run.signals(:,1)-reference.run.signals(:,1),inf)<1e-6 && ...
                abs(R.summary.FrontCommand_deg-reference.summary.FrontCommand_deg)<1e-8 && ...
                R.options.lowSpeedHandover==reference.options.lowSpeedHandover && isequal(R.road,reference.road), ...
                'The 2WS and 4WS runs must start from matching conditions in %s.',cases(c));
            assert(all(R.run.requested(1,:)==0) && all(R.run.x(11,:)==0), ...
                'Rear steering must be fixed in the 2WS run.');
        end
        [rows{m,c}, comparison(c,m)] = eclassCarSimDiagnostics(R,p); %#ok<AGROW>
    end
end
summary = vertcat(rows{:});
save(fullfile(outputRoot,'eclassP0Summary.mat'),'summary','comparison');
disp(summary);
end
