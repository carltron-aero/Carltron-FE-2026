function projectFile = buildCarltronMatrixProject(folder)
% Register the offline evidence, native model and executable shortcuts.
arguments
    folder (1,1) string
end
assert(isfile(fullfile(folder,"evidence","trace-index.json")), ...
    "Assemble the standalone project with its evidence first.");
assert(isempty(dir(fullfile(folder,"*.prj"))),"A project already exists at this path.");
entries = dir(fullfile(folder,"**","*"));
files = fullfile(string({entries(~[entries.isdir]).folder}),string({entries(~[entries.isdir]).name}));
project = matlab.project.createProject(Name="Carltron Matrix",Folder=folder,DefinitionFilesType="SingleFile");
cleanup = onCleanup(@()close(project));
addFile(project,files);
matlabFiles = fullfile(folder,"models","simulink","matrix-project");
mission = fullfile(folder,"models","simulink","full-mission");
paths = [matlabFiles,mission,fullfile(mission,"field-test")];
addFile(project,paths);
addPath(project,paths);
addShortcut(project, [fullfile(folder,"README.md"), ...
    fullfile(mission,"field-test","results","carltron_sensor_mission.slx"), ...
    fullfile(matlabFiles,"verifySavedEvidence.m"), ...
    fullfile(matlabFiles,"reconstructColourFailures.m"), ...
    fullfile(matlabFiles,"rerunClockwiseMission.m"), ...
    fullfile(matlabFiles,"verifyRecordedRobotResults.m")], ...
    Name=["Start here","Inspect the Simulink model","Verify archived evidence", ...
          "Reconstruct colour failures","Rerun the key experiment","Verify recorded robot results"], ...
    Group="Carltron Matrix");
definition = dir(fullfile(folder,"*.prj"));
assert(isscalar(definition),"Expected one project entry file.");
projectFile = fullfile(folder,string(definition.name));
end
