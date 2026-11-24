function results = runMissionLab(pythonExecutable,destination,selection,fieldResponse,sensorTelemetry)
% Run closed-loop controller/plant tests without hardware or desktop access.
arguments
    pythonExecutable (1,1) string
    destination (1,1) string = string(tempname)
    selection (1,1) string = "all"
    fieldResponse double = []
    sensorTelemetry (1,1) logical = false
end
root = string(fileparts(mfilename('fullpath')));
if ~isempty(fieldResponse)
    assert(numel(fieldResponse)==4 && all(isfinite(fieldResponse) & fieldResponse>0,'all'));
    oldPath=path; restorePath=onCleanup(@()path(oldPath)); addpath(fullfile(root,'field-test'));
end
if ~isfolder(destination), mkdir(destination); end
environment=pyenv;
if strcmp(environment.Status,'NotLoaded')
    pyenv(Version=pythonExecutable,ExecutionMode='InProcess');
end
environment=pyenv;
assert(strcmpi(environment.ExecutionMode,'InProcess'), 'Start a fresh MATLAB with in-process Python.');
pythonPath = py.sys.path;
pythonPath.insert(int32(0),char(root));
py.importlib.import_module('mission_bridge');
config = Simulink.fileGenControl('getConfig');
restore = onCleanup(@()Simulink.fileGenControl('setConfig','config',config));
Simulink.fileGenControl('set','CacheFolder',tempname,'CodeGenFolder',tempname,'createDir',true);
assert(~sensorTelemetry || ~isempty(fieldResponse),"Sensor telemetry requires the field response.");
model = buildMissionLab(root,destination,fieldResponse,sensorTelemetry);
load_system(fullfile(destination,model+".slx"));
closeModel = onCleanup(@()close_system(model,0));
nominal = struct('id','late-green', 'direction','COUNTER','slot','right_60_50','color','GREEN', ...
    'speed',.7, 'silence',[0 0], 'dynamics',[3 3 1 .01 .109576 .107861], ...
    'guard',[0 .1968 sqrt(2)*.025 .015 .25 2.1]);
cases = repmat(nominal, 1, 5);
cases(2).id = 'mirrored-late-red'; cases(2).direction = 'CLOCK'; cases(2).slot = 'left_60_50'; cases(2).color = 'RED';
cases(3).id = 'authorization-gap'; cases(3).silence = [12 12.16];
cases(4).id = 'slower-brake'; cases(4).dynamics(2) = 2.4;
cases(5).id = 'combined'; cases(5).silence = [12 12.16]; cases(5).dynamics(2) = 2.4;
if selection=="smoke"
    cases=cases(1);
elseif selection~="all"
    cases=jsondecode(fileread(selection));
end
names = ["xM" "yM" "headingRad" "speedMps" "yawRateDegS" "targetMps" "steering" "rolling" ...
    "done" "elapsedS" "laps" "commandSilence" "authorized" "brake" "phase" "expired" ...
    "signRetreat" "knownSign" "signXM" "signYM" "signRangeM" "appliedTargetMps" ...
    "guardLimited" "guardCapMps"];
if ~isempty(fieldResponse), names(end+1)="fieldResponseActive"; end
results = cell(1,numel(cases));
workspace = get_param(model,'ModelWorkspace');
for k = 1:numel(cases)
    if iscell(cases)
        scenario = cases{k};
    else
        scenario = cases(k);
    end
    fprintf('Running %s through the archived controller.\n',scenario.id);
    assignin(workspace,'scenarioJson',jsonencode(scenario));
    assignin(workspace,'vehicleDynamics',scenario.dynamics);
    assignin(workspace,'guardDesign',scenario.guard);
    simulated = sim(model);
    report = jsondecode(get_param([model '/Competition controller and motion authority'],'UserData'));
    trace = squeeze(simulated.missionTrace.Data);
    if ~simulated.missionTrace.IsTimeFirst, trace = trace'; end
    assert(size(trace,2) == numel(names));
    rows = array2table(trace,VariableNames=names);
    assert(max(abs(simulated.missionTrace.Time - rows.elapsedS)) < 1e-5);
    late = rows.expired>0;
    assert(all(rows.targetMps(late)==0 & rows.authorized(late)==0 & rows.brake(late)==1));
    changed = rows.guardLimited>0;
    assert(all(rows.appliedTargetMps(changed)>=0 & rows.appliedTargetMps(changed)<rows.targetMps(changed)));
    assert(all(rows.authorized(changed)>0 & rows.brake(changed)==0 & rows.knownSign(changed)==0));
    caseFolder = fullfile(destination,scenario.id);
    if ~isfolder(caseFolder), mkdir(caseFolder); end
    writetable(rows,fullfile(caseFolder,"trajectory.csv"));
    if sensorTelemetry
        sensorOutput=simulated.sensorTrace;
        sensorRows=squeeze(sensorOutput.Data);
        if ~sensorOutput.IsTimeFirst, sensorRows=sensorRows'; end
        assert(size(sensorRows,1)==height(rows) && size(sensorRows,2)==9);
        assert(max(abs(sensorOutput.Time-rows.elapsedS))<1e-5);
        labels=["estimatedX","estimatedY","estimatedYaw","scanAgeMs","scanSequence", ...
            "cameraVote","voteConfidence","emptyFallbacksRejected","acceptedWallFits"];
        measurements=array2table([rows.elapsedS,sensorRows],VariableNames=["elapsedS",labels]);
        writetable(measurements,fullfile(caseFolder,"sensors-at-steering.csv"));
    end
    report.elapsedS = rows.elapsedS(end);
    report.expiredTicks = nnz(late);
    report.cappedTicks = nnz(changed);
    if ~isempty(fieldResponse)
        report.fieldResponseParameters=fieldResponse(:)';
        report.fieldResponseTicks=nnz(rows.fieldResponseActive);
        assert(all(rows.targetMps(rows.fieldResponseActive>0)>0));
    end
    lastExpiry = find(late,1,'last');
    report.resumedAfterExpiry = ~isempty(lastExpiry) && any(rows.authorized(lastExpiry+1:end) & ...
        abs(rows.targetMps(lastExpiry+1:end))>0);
    results{k} = report;
    writeReport(fullfile(caseFolder,"report.json"),report);
    fprintf('%s: parked=%d verified=%d in %.2f s, %d expiry ticks.\n', ...
        scenario.id,report.parked,report.verified,report.elapsedS,report.expiredTicks);
end
writeReport(fullfile(destination,"mission-results.json"),results);
end

function writeReport(path,value)
f = fopen(path,"w");
assert(f>=0);
closeFile = onCleanup(@()fclose(f));
fprintf(f,"%s\n",jsonencode(value,PrettyPrint=true));
end
