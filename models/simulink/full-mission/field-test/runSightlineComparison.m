function scores = runSightlineComparison(pythonExecutable, destination, selection)
% Reproduce matched reference and candidate missions with a native Simulink plant.
arguments
    pythonExecutable (1,1) string
    destination (1,1) string
    selection (1,1) string = "all"
end
field = string(fileparts(mfilename('fullpath')));
mission = string(fileparts(field));
script = fullfile(field,'compareSightline.py');
if ~isfolder(destination), mkdir(destination); end
runPython("prepare");
fixtures = jsondecode(fileread(fullfile(destination,'frozen-fixtures.json')));
reference = fullfile(field,'results','sightline-frozen-fixtures.json');
if isfile(reference)
    assert(isequal(fixtures,jsondecode(fileread(reference))),"The generated campaign differs from the archived inputs.");
end
names = string(fieldnames(fixtures.fixtures));
assert(selection=="all" || any(selection==names),"Unknown sightline scenario.");
if selection~="all", names=selection; end
oldPath = path;
restore = onCleanup(@()path(oldPath));
addpath(mission);
parameters = readmatrix(fullfile(field,'results','parameters.csv'));
for name = names(:)'
    runMissionLab(pythonExecutable,fullfile(destination,name), ...
        fullfile(destination,name+".json"),parameters,true);
end
runPython("score");
scores = jsondecode(fileread(fullfile(destination,'paired-scores.json')));

    function runPython(stage)
        parts = [pythonExecutable,script,stage,destination];
        assert(all(~contains(parts,["""",newline]),'all'));
        [status,output] = system(strjoin('"' + parts + '"'));
        fprintf('%s',output);
        assert(status==0,"Sightline %s stage failed (%d).",stage,status);
    end
end
