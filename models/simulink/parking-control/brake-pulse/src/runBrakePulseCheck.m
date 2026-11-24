function result = runBrakePulseCheck(study, brake, output)
% Evaluate the same two brake-delay assumptions on an archived physical pulse.
arguments
    study (1,1) string
    brake (1,1) string
    output (1,1) string = fullfile(study,"observed-pulse-reproduced.json")
end
pulse = jsondecode(fileread(fullfile(study,"data","observed-pulse-comparison.json")));
model = jsondecode(fileread(fullfile(brake,"results","brake-scores.json")));
choice = model.modelSelection;
fit = choice.calibrationModels(string(choice.methods) == string(choice.selected));
assert(isscalar(fit));
noDelay = fit;
noDelay.delay = 0;

measured = pulse.samples;
clock = [measured.fromBrakeWriteMs];
speed = [measured.speedMps];
duration = pulse.durationMs;
shifts = -5:5:5;
assert(all(diff(clock)>0) && clock(1)<min(shifts) && clock(end)>duration+max(shifts));
onset = interp1(clock,speed,shifts);
atRelease = interp1(clock,speed,duration+shifts);
delayed = fullBrakeVelocity(duration/1000,onset,fit);
immediate = fullBrakeVelocity(duration/1000,onset,noDelay);
bracketed = immediate <= atRelease & atRelease <= delayed;
result = struct('run',pulse.run,'cycle',pulse.cycle,'durationMs',duration, ...
    'modelDelayMs',1000*fit.delay,'clockShiftsMs',shifts,'initialSpeedMps',onset, ...
    'measuredReleaseMps',atRelease,'immediateReleaseMps',immediate, ...
    'delayedReleaseMps',delayed,'bracketed',bracketed);
file = fopen(output,'w','n','UTF-8');
assert(file>0,'Cannot open %s.',output);
cleanup = onCleanup(@() fclose(file));
fprintf(file,'%s\n',jsonencode(result,'PrettyPrint',true));
end
