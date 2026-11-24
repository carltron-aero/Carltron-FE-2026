function result = verifyParkingLaunchDeployment(path)
% Reconstruct the first applied Drive/Brake duty from the saved motor writes.
arguments
    path (1,1) string = fullfile(string(fileparts(mfilename('fullpath'))), ...
        "applied-launch.json")
end
data = jsondecode(fileread(path));
trials = data.cycles;
assert(isequal([trials.cycle],1:data.plannedCycles),'Incomplete scheduled cycle list.');
checks = struct('cycle',{},'laneCm',{},'completed',{},'qualified',{}, ...
    'configuredDutyPct',{},'requestedDutyPct',{},'appliedDutyPct',{},'timeToWriteMs',{});
for k = 1:numel(trials)
    trial = trials(k);
    check = struct('cycle',trial.cycle,'laneCm',trial.laneCm,'completed',trial.completed, ...
        'qualified',false,'configuredDutyPct',[],'requestedDutyPct',[], ...
        'appliedDutyPct',[],'timeToWriteMs',[]);
    first = trial.firstCommand;
    if ~isempty(first)
        check.configuredDutyPct = 100*first.configuredInitialFraction;
        check.requestedDutyPct = 100*first.requestedFraction;
        check = verifyFirstWrite(first,string(trial.receiptPolicy),check);
    end
    checks(k,1) = check;
end
qualified = checks([checks.qualified]);
assert(~isempty(qualified),'No first motor writes satisfied the verification conditions.');
writeDelay = [qualified.timeToWriteMs];
result = struct('run',data.run,'plannedCycles',data.plannedCycles,'completedCycles', ...
    nnz([checks.completed]),'qualifiedCycles',numel(qualified), ...
    'laneWidthsCm',unique([qualified.laneCm]), ...
    'appliedDutyPctRange',[min([qualified.appliedDutyPct]),max([qualified.appliedDutyPct])], ...
    'maxRequestErrorPctPoints',max(abs([qualified.appliedDutyPct]-[qualified.requestedDutyPct])), ...
    'timeToWriteMsRange',[min(writeDelay),max(writeDelay)],'cycles',checks);
end

function check = verifyFirstWrite(first,receiptPolicy,check)
period = first.periodNs(:).';
duty = first.dutyBeforeNs(:).';
if receiptPolicy ~= "preload_launch" || string(first.observedPolicy) ~= receiptPolicy || ...
        string(first.phase) ~= "acquire" || first.requestedFraction <= 0 || ...
        any(~isfinite([period,duty])) || numel(period) ~= 2 || numel(duty) ~= 2 || ...
        any(period <= 0) || ~isequal(period,duty)
    return
end
for write = reshape(first.writes,1,[])
    index = write.channel-1;   % pwm2 is reverse and pwm3 is forward.
    assert(ismember(index,[1,2]),'Expected a motor PWM write.');
    assert(first.tickNs <= write.completedNs && write.completedNs < first.nextTickNs, ...
        'Motor write lies outside the first command interval.');
    if string(write.field) == "period"
        return
    end
    assert(string(write.field) == "duty_cycle" && write.valueNs >= 0 && write.valueNs <= period(index), ...
        'Expected a valid duty register value.');
    duty(index) = write.valueNs;
    if duty(2) == period(2) && duty(1) < period(1)
        applied = (period(1)-duty(1))/period(1);
        check.qualified = abs(applied-first.requestedFraction) <= 1/period(1);
        check.appliedDutyPct = 100*applied;
        check.timeToWriteMs = (write.completedNs-first.tickNs)/1e6;
        return
    end
end
end
