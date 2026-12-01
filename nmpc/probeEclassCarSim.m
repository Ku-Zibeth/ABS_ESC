function output = probeEclassCarSim(outputDir)
%PROBEECLASSCARSIM Check physical import signs and the returned channel order.
if nargin == 0, outputDir = tempname(); end
[road,opt] = eclassSplitMuScenario();
front = deg2rad(1.17);
[vs,io] = prepareEclassCarSim(outputDir,'F:\CarSim',opt.initialSpeed,road,front);
cleanup = onCleanup(@() vs.Close());
initial = double(vs.Outputs());
base = [1.17,1.17,0,0, 0,0,0,0, io.fixedMu,io.fixedMu,0];
t = vs.StartTime;
for k = 1:300
    t = t+0.005;
    coast = double(vs.Advance(t,NET.convertArray(base,'System.Double')));
end
command = base;
command(3:4) = 1;
command(5:8) = [-400,-600,-150,-200];
command([9,13]) = 0.4;
for k = 1:10
    t = t+0.005;
    brake = double(vs.Advance(t,NET.convertArray(command,'System.Double')));
end
output = table(io.exports(:),initial(:),coast(:),brake(:), ...
    'VariableNames',{'Channel','Initial','Coast','Brake'});
disp(output);
assert(initial(1) > 59.5 && initial(1) < 60.5 && coast(5)-initial(5) > 23, ...
    'Initial speed or VS Solver time stepping is inconsistent.');
assert(norm(brake(11:14)-command(5:8),inf) < 2, 'Four wheel brake inputs were not applied.');
assert(norm(brake(17:18)-coast(17:18)-1,inf) < 0.15, 'Rear steering inputs were not applied.');
assert(abs(brake(35)-0.4)<1e-8 && abs(brake(39)-0.4)<1e-8, 'Tire friction inputs were not applied.');
fprintf('Verified CarSim native step %.4f s.\n',vs.StepSize);
end
