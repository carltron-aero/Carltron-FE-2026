function comparison = matrixRunComponentComparison(pythonExecutable,destination)
% Run the registration-only and approach-only versions of the delayed cases.
arguments
    pythonExecutable (1,1) string
    destination (1,1) string = string(tempname)
end
mission = fullfile(matrixEvidenceRoot(),"models","simulink","full-mission");
field = fullfile(mission,"field-test");
script = fullfile(field,"ablateSightline.py");
if ~isfolder(destination), mkdir(destination); end
runPython("prepare");
recipes = jsondecode(fileread(fullfile(destination,"ablation-fixtures.json")));
parameters = readmatrix(fullfile(field,"results","parameters.csv"));
for name = string(fieldnames(recipes))'
    runMissionLab(pythonExecutable,fullfile(destination,name), ...
        fullfile(destination,name+".json"),parameters,true);
end
runPython("score");
comparison = jsondecode(fileread(fullfile(destination,"ablation-scores.json")));

    function runPython(stage)
        parts = [pythonExecutable,script,stage,destination];
        assert(all(~contains(parts,["""",newline]),'all'));
        [status,output] = system(strjoin('"' + parts + '"'));
        fprintf('%s',output);
        assert(status==0,"Component comparison %s failed (%d).",stage,status);
    end
end
