function witnesses = matrixTraceCounterexamples(pythonExecutable, destination)
% Reconstruct suspicious frames and remove pillars until the vote changes.
arguments
    pythonExecutable (1,1) string = ""
    destination (1,1) string = string(tempname)
end
if pythonExecutable==""
    environment = pyenv;
    pythonExecutable = string(environment.Executable);
end
assert(strlength(pythonExecutable)>0,"Select a Python 3.12 interpreter with pyenv before running the search.");
root = matrixEvidenceRoot();
script = fullfile(root,"models","simulink","full-mission","field-test","findColourCounterexamples.py");
if ~isfolder(destination), mkdir(destination); end
export = fullfile(destination,"colour-counterexamples.json");
parts = [pythonExecutable,script,root,export];
assert(all(~contains(parts,["""",newline]),'all'));
[code,output] = system(strjoin('"' + parts + '"'));
fprintf('%s',output);
assert(code==0,"Counterexample replay exited with code %d.",code);
witnesses = jsondecode(fileread(export));
fprintf('Reduced counterexamples written to %s\n',export);
end
