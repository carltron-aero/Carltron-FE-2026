function scores = matrixRunKeyExperiment(pythonExecutable, destination)
% Run both controllers on the same delayed green-pillar mission in Simulink.
arguments
    pythonExecutable (1,1) string = ""
    destination (1,1) string = string(tempname)
end
if pythonExecutable==""
    environment = pyenv;
    pythonExecutable = string(environment.Executable);
end
assert(strlength(pythonExecutable)>0,"Select a Python 3.12 interpreter with pyenv before simulation.");
scores = runSightlineComparison(pythonExecutable,destination,"late_cw");
fprintf('Raw traces, model and comparison written to %s\n',destination);
end
