function scores = runSightlineBoundary(pythonExecutable,destination)
% Sweep reveal distance and camera delivery delay on a fixed Simulink course.
arguments
    pythonExecutable (1,1) string
    destination (1,1) string = string(tempname)
end
field = string(fileparts(mfilename('fullpath')));
script = fullfile(field,"sightlineBoundary.py");
oldPath = path;
restore = onCleanup(@()path(oldPath));
addpath(fileparts(field));
runPython("prepare");
parameters = readmatrix(fullfile(field,"results","parameters.csv"));
runMissionLab(pythonExecutable,destination,fullfile(destination,"boundary-fixtures.json"),parameters,true);
runPython("score");
scores = jsondecode(fileread(fullfile(destination,"boundary-scores.json")));

    function runPython(stage)
        parts = [pythonExecutable,script,stage,destination];
        assert(all(~contains(parts,["""",newline]),"all"));
        [status,output] = system(strjoin('"' + parts + '"'));
        fprintf('%s',output);
        assert(status==0,"Boundary study %s failed (%d).",stage,status);
    end
end
