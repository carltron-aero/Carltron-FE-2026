function summary = runMissionTiming(out)
% Re-evaluate the age limits on saved field inputs with no hardware access.
arguments
    out (1,1) string = string(tempname)
end
root = string(fileparts(mfilename('fullpath')));
if ~isfolder(out), mkdir(out); end
config = Simulink.fileGenControl('getConfig');
restore = onCleanup(@()Simulink.fileGenControl('setConfig','config',config));
Simulink.fileGenControl('set','CacheFolder',tempname,'CodeGenFolder',tempname,'createDir',true);
ticks = readtable(fullfile(root,"timing.csv"),TextType="string");
ages = [ticks.mapAgeMs ticks.snapshotAgeMs];
assert(all(ages(isfinite(ages))>=0));
ages(ismissing(ages)) = -1;
boundary = [-1 60; 0 -1; 199.999 59.999; 200 60; 299.999 60.001; 300 0; 334 0];
expected = [-1 -1 -1 1; 0 0 0 0; 0 0 1 0; 1 0 2 1; 1 1 2 1; 2 1 2 0; 2 2 2 0];
model = 'carltron_mission_timing';
load_system('simulink');
assert(~bdIsLoaded(model), "Close the existing mission timing model before rebuilding.");
new_system(model);
closeModel = onCleanup(@()close_system(model,0));
values = [ages; boundary];
set_param(model,'Solver','FixedStepDiscrete','FixedStep','1','StopTime',num2str(size(values,1)-1), ...
    'ReturnWorkspaceOutputs','on');
workspace = get_param(model,'ModelWorkspace');
assignin(workspace,'recordedAges',[(0:size(values,1)-1)' values]);
add_block('simulink/Sources/From Workspace',[model '/Map and safety ages'], ...
    'VariableName','recordedAges','Interpolate','off','SampleTime','1', ...
    'OutputAfterFinalValue','Holding final value','Position',[52 103 204 153]);
block = [model '/Classify age without changing commands'];
add_block('simulink/User-Defined Functions/MATLAB Function',block,'Position',[280 81 523 174]);
chart = find(sfroot,'-isa','Stateflow.EMChart','Path',block);
chart.Script = fileread(fullfile(root,"evaluateSupportAge.m"));
add_block('simulink/Sinks/To Workspace',[model '/Three policies and safety threshold'], ...
    'VariableName','policies','SaveFormat','Timeseries','Position',[600 103 815 153]);
add_line(model,'Map and safety ages/1','Classify age without changing commands/1');
add_line(model,'Classify age without changing commands/1','Three policies and safety threshold/1');
note = Simulink.Annotation(model,'Recorded steering ticks from two driven three-lap missions, followed by seven boundary checks.');
note.Position = [45 29 815 61];
note = Simulink.Annotation(model,'Each solver step indexes one row. The original elapsed seconds stay in the CSV. Outputs are diagnostic.');
note.Position = [45 211 815 250];
save_system(model,fullfile(out,model+".slx"));
simulation = sim(model);
policy = squeeze(simulation.policies.Data)';
assert(isequal(size(policy),[size(values,1) 4]));
assert(isequal(policy(height(ticks)+1:end,:),expected));
names = ["nativeAge" "stamp34msLate" "delay100ms" "snapshotAtLeast60ms"];
predictions = [ticks array2table(policy(1:height(ticks),:),VariableNames=names)];
writetable(predictions,fullfile(out,"timing-predictions.csv"));
runIDs = unique(ticks.run,'stable');
records = zeros(numel(runIDs),11);
for i = 1:numel(runIDs)
    rows = predictions(predictions.run==runIDs(i),:);
    laps = rows(rows.lap>0,:);
    observed = laps.nativeAge>=0;
    assert(all(laps.loggedCoastRequest(observed) == (laps.nativeAge(observed)==1)));
    records(i,:) = [height(laps),nnz(observed),nnz(laps.nativeAge==1),nnz(laps.nativeAge==2), ...
        nnz(laps.stamp34msLate==1),nnz(laps.stamp34msLate==2), ...
        nnz(laps.delay100ms==1),nnz(laps.delay100ms==2), ...
        nnz(laps.snapshotAtLeast60ms),nnz(rows.snapshotAtLeast60ms),nnz(laps.appliedMode=="brake")];
end
summary = [table(runIDs,VariableNames="run") array2table(records,VariableNames= ...
    ["lapTicks","observedMapAges","mapCoast","mapBrake","lateCoast","lateBrake", ...
    "delayCoast","delayBrake","lapSnapshotCrossings","missionSnapshotCrossings","loggedLapBrakeTicks"])];
writetable(summary,fullfile(out,"timing-summary.csv"));
disp(summary);
end
