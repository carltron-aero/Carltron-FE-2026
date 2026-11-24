function runPillarMatrix(pythonExecutable,destination,stage)
% Use MATLAB for case generation and analysis, then score native Simulink trajectories.
arguments
    pythonExecutable (1,1) string
    destination (1,1) string
    stage (1,1) string {mustBeMember(stage,["all","replay","mission","disturbances","existing","approach"])} = "all"
end
field = string(fileparts(mfilename('fullpath')));
mission = string(fileparts(field));
files = buildPillarMatrix(destination);
if stage=="disturbances"
    report = fullfile(destination,'disturbance-replay-results.json');
    runPython(pythonExecutable,fullfile(field,'replay_pillar_decision.py'),report,"--cases",files.disturbanceReplay);
    analysePillarMatrix(report,destination,false);
end
if any(stage==["all","replay"])
    report = fullfile(destination,'recorded-results.json');
    runPython(pythonExecutable,fullfile(field,'replay_pillar_decision.py'),report,"--cases",files.replay);
    analysePillarMatrix(report,destination);
end
if stage~="replay"
    oldPath = path;
    cleanup = onCleanup(@()path(oldPath));
    addpath(mission);
    params = readmatrix(fullfile(field,'results','parameters.csv'));
    out = fullfile(destination,'missions');
    cases = files.mission;
    if stage=="disturbances", cases = files.disturbanceMission; end
    if stage=="existing", cases = files.existingMission; end
    if stage=="approach", cases = files.approachMission; end
    runMissionLab(pythonExecutable,out,cases,params,true);
    runPython(pythonExecutable,fullfile(field,'scoreCourses.py'),out,fullfile(destination,'mission-scores.json'));
    if stage=="disturbances"
        runPython(pythonExecutable,fullfile(field,'scoreSceneDisturbances.py'),destination, ...
            fullfile(destination,'disturbance-summary.json'));
    end
    if stage=="existing"
        runPython(pythonExecutable,fullfile(field,'exportExistingPillar.py'),destination,destination);
    end
    if stage=="approach"
        runPython(pythonExecutable,fullfile(field,'scoreApproachReveal.py'),destination, ...
            fullfile(destination,'approach-reveal-scores.json'));
    end
end
end

function runPython(executable,varargin)
parts = [executable,string(varargin)];
assert(all(~contains(parts,["""",newline]),'all'),'Unexpected quote or newline in command arguments.');
[code,output] = system(strjoin('"' + parts + '"'));
fprintf('%s',output);
assert(code==0,'Python stage exited with code %d.',code);
end
