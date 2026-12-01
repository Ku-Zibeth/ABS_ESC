function [solver, options] = prepareEclassCarSim(caseDir, carSimRoot, initialSpeed, road, front)
%PREPAREECLASSCARSIM Clone the expanded CarSim input and apply external I/O.
project = fileparts(fileparts(fileparts(mfilename('fullpath'))));
program = fullfile(carSimRoot,'CarSim2024.1_Prog');
database = fullfile(carSimRoot,'CarSim2024.1_Data');
solverDirectory = fullfile(program,'Programs','solvers');
assert(isfile(fullfile(solverDirectory,'carsim_64.dll')), 'CarSim 2024.1 solver library was not found.');
echo = fileread(fullfile(project,'EclassCarData.txt'));
run = regexp(echo,'(?m)^! Echo: (Results\\[^\r\n]+)\\LastRun_echo\.par', 'tokens','once');
assert(~isempty(run), 'Cannot locate the source CarSim run from its vehicle echo.');
source = fullfile(database,run{1},'Run_all.par');
contents = fileread(source);
assert(~isempty(regexp(contents,'\r?\nEND\s*$','once')), 'Invalid CarSim expanded input file.');
contents = regexprep(contents,'\r?\nEND\s*$','');

wheel = ["L1", "R1", "L2", "R2"];
imports = ["IMP_STEER_"+wheel,"IMP_MYBK_"+wheel,"IMP_MUX_"+wheel,"IMP_MUY_"+wheel,"IMP_THROTTLE_ENGINE"];
exports = ["Vx","Vy","AV_Y","Yaw","Xcg_TM","Ycg_TM", "AVy_"+wheel, ...
    "My_Bk_"+wheel,"Steer_"+wheel,"Kappa_"+wheel,"Fz_"+wheel, ...
    "Xctc_"+wheel,"Yctc_"+wheel,"MuX_"+wheel,"MuY_"+wheel, ...
    "Alpha_"+wheel,"Fx_"+wheel,"Fy_"+wheel,"Ax","Ay"];
fixedMu = [road.muLeft,road.muRight,road.muLeft,road.muRight];
defaults = [rad2deg([front,front,0,0]), zeros(1,4), fixedMu, fixedMu, 0];
options.exports = exports;
options.fixedMu = fixedMu;

if ~isfolder(caseDir), mkdir(caseDir); end
inputFile = fullfile(caseDir,'eclass_input.par');
simfile = fullfile(caseDir,'eclass_external.sim');
root = fullfile(caseDir,'carsim');
configuration = ["IUNIT 1", "OPT_ERROR_DIALOG 0", "OPT_STOP 0", "TSTOP 20", ...
    "OPT_SC 0", "OPT_DM 0", "OPT_ABS_CTRL(1) 0", "OPT_ABS_CTRL(2) 0", ...
    "OPT_STEER_EXT(1) 4", "OPT_STEER_EXT(2) 4", "SV_VXS " + string(initialSpeed*3.6), ...
    "SPEED_TARGET_CONSTANT " + string(initialSpeed*3.6), "OPT_ALL_WRITE 0"];
importLines = strings(size(imports));
for i = 1:numel(imports)
    importLines(i) = sprintf('IMPORT %s Replace %.10g',imports(i),defaults(i));
end
exportLines = "EXPORT " + exports;
writeText(inputFile,[string(contents),configuration,importLines,exportLines,"END"]);
writeText(simfile,["SIMFILE", "FILEBASE " + root, "INPUT " + string(inputFile), ...
    "INPUTARCHIVE " + root + "_all.par", "ECHO " + root + "_echo.par", ...
    "FINAL " + root + "_end.par", "LOGFILE " + root + "_log.txt", "ERDFILE " + root + ".vs", ...
    "PROGDIR " + string(program), "DATADIR " + string(database), ...
    "PRODUCT_ID CarSim", "PRODUCT_VER 2024.1", "VEHICLE_CODE i_i", "EXT_MODEL_STEP 0.0005", ...
    "PORTS_IMP " + string(numel(imports)), "PORTS_EXP " + string(numel(exports)), ...
    "DLLFILE " + string(fullfile(solverDirectory,'carsim_64.dll')), "END"]);

persistent bridgeLoaded
if isempty(bridgeLoaded)
    compiler = fullfile(getenv('WINDIR'),'Microsoft.NET','Framework64','v4.0.30319','csc.exe');
    buildDir = tempname();
    mkdir(buildDir);
    dll = fullfile(buildDir,'AbsescVsBridge.dll');
    bridge = fullfile(project,'nmpc','carsim','VsSolverBridge.cs');
    [status,out] = system(sprintf('"%s" /nologo /target:library /out:"%s" "%s"',compiler,dll,bridge));
    assert(status == 0, 'Failed to build VS Solver bridge: %s',out);
    NET.addAssembly(dll);
    bridgeLoaded = true;
end
solver = Absesc.VsSolverBridge(solverDirectory,simfile,int32(numel(imports)),int32(numel(exports)));
end

function writeText(path, lines)
fid = fopen(path,'w','n','UTF-8');
assert(fid >= 0, 'Cannot write CarSim configuration: %s',path);
cleanup = onCleanup(@() fclose(fid));
fprintf(fid,'%s\n',join(lines,newline));
end
