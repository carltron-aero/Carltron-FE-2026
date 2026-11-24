function [trace,report,outline] = matrixReadMission(folder)
argumentRoot = matrixEvidenceRoot();
trace = readtable(fullfile(folder,"trajectory.csv"),VariableNamingRule="preserve");
report = jsondecode(fileread(fullfile(folder,"report.json")));
outlineFile = fullfile(argumentRoot,"models","simulink","full-mission","runtime","src","prod","robot_core","parking_body.json");
outline = jsondecode(fileread(outlineFile));
end
