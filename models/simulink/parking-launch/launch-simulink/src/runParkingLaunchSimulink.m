function report = runParkingLaunchSimulink(study, transfer, outputFolder)
% Build the native model and compare its event times with the earlier analysis.
arguments
    study (1,1) string
    transfer (1,1) string
    outputFolder (1,1) string = fullfile(study,"reproduced")
end
inputs = jsondecode(fileread(fullfile(transfer,"data","transfer-fixture.json")));
scores = jsondecode(fileread(fullfile(transfer,"transfer-results.json")));
calibration = jsondecode(fileread(fullfile(fileparts(transfer),"launch","launch-results.json")));
cases = scores.cases;
threshold = calibration.fit.thresholdDuty;
assert(threshold==scores.sourceThresholdDuty);
tick = .0005;
comparisonPair = cases(strcmp({cases.version},"v73") & [cases.pair]==2);
primary = comparisonPair(strcmp({comparisonPair.variant},"baseline"));
preload = comparisonPair(strcmp({comparisonPair.variant},"preload_launch"));
assert(isscalar(primary) && isscalar(preload));
cfg = struct('tickS',tick,'stopS',2.0,'motionDuty',threshold, ...
    'baseline',arm(primary,inputs.policy),'preload',arm(preload,inputs.policy));
if ~isfolder(outputFolder)
    mkdir(outputFolder);
end
model = buildParkingLaunchSimulink(outputFolder,cfg);
load_system(fullfile(outputFolder,[model '.slx']));
closeModel = onCleanup(@()close_system(model,0));
preview = sim(simulation(model,cfg));
assert(isa(preview.baseline,'timeseries') && isa(preview.preload,'timeseries'));
assert(isequal(preview.baseline.Time,preview.preload.Time));
previewData = [preview.baseline.Time(:),preview.baseline.Data(:),preview.preload.Data(:)];
assert(size(previewData,1)==1+round(cfg.stopS/tick));
writematrix(previewData,fullfile(outputFolder,'pair-2-traces.csv'));

perCase = cell(1,numel(cases));
for i = 1:numel(cases)
    measured = cases(i);
    cfg.baseline = arm(measured,inputs.policy);
    inheritedRate = calibration.fit.rampPerSecond;
    cfg.preload = cfg.baseline;
    cfg.preload.earlySlew = inheritedRate;
    cfg.preload.slowSlew = inheritedRate;
    out = sim(simulation(model,cfg));
    tPolicy = firstThreshold(out.baseline,threshold);
    tSame = firstThreshold(out.preload,threshold);
    assert(abs(tPolicy-measured.policyPredictionS)<=.003);
    assert(abs(tSame-measured.fixedRampPredictionS)<=tick+1e-10);
    perCase{i} = struct('version',measured.version,'slot',measured.slot, ...
        'policyThresholdS',tPolicy,'analyticPolicyS',measured.policyPredictionS, ...
        'originalRampThresholdS',tSame,'analyticOriginalRampS',measured.fixedRampPredictionS, ...
        'opticalMotionS',measured.opticalMotionS);
end
checks = [perCase{:}];

% Use the archived control mode change only for this retrospective diagnosis.
exception = cases(strcmp({cases.version},"v73") & [cases.slot]==1);
assert(isscalar(exception));
cfg.baseline = arm(exception,inputs.policy);
cfg.preload = cfg.baseline;
cfg.preload.regulateAtS = exception.firstRegulateCommandS;
diagnostic = sim(simulation(model,cfg));
withoutGate = firstThreshold(diagnostic.baseline,threshold);
withGate = firstThreshold(diagnostic.preload,threshold);
exceptionData = [diagnostic.baseline.Time(:),diagnostic.baseline.Data(:),diagnostic.preload.Data(:)];
writematrix(exceptionData,fullfile(outputFolder,'logged-mode-traces.csv'));
report = struct('solverTickS',tick,'thresholdDuty',threshold, ...
    'traceColumns',{{'time_s','first_arm_duty','second_arm_duty'}}, ...
    'nativeChecks',checks, ...
    'maxPolicyDifferenceMs',1000*max(abs([checks.policyThresholdS]-[checks.analyticPolicyS])), ...
    'maxFrozenDifferenceMs',1000*max(abs([checks.originalRampThresholdS]-[checks.analyticOriginalRampS])), ...
    'pair2',struct('baselineSlot',primary.slot,'preloadSlot',preload.slot, ...
    'nativeBaselineS',firstThreshold(preview.baseline,threshold), ...
    'nativePreloadS',firstThreshold(preview.preload,threshold), ...
    'opticalBaselineS',primary.opticalMotionS,'opticalPreloadS',preload.opticalMotionS), ...
    'loggedModeDiagnostic',struct('version',exception.version,'slot',exception.slot, ...
    'loggedSwitchS',exception.firstRegulateCommandS,'loggedSwitchDuty',exception.regulationEntryDuty, ...
    'assumedRegulationSlew',cfg.preload.regulateSlew, ...
    'openLoopThresholdS',withoutGate,'loggedModeThresholdS',withGate, ...
    'actualRequestedThresholdS',exception.observedCommandThresholdCrossingS, ...
    'opticalMotionS',exception.opticalMotionS));
filename = fullfile(outputFolder,'native-verification.json');
file = fopen(filename,'w','n','UTF-8');
assert(file>0,'Cannot open %s.',filename);
closeReport = onCleanup(@()fclose(file));
fprintf(file,'%s\n',jsonencode(report,'PrettyPrint',true));
end

function result = arm(row,p)
result = struct('initialDuty',row.initialCommandDuty,'knee',p.legacyTransitionDuty, ...
    'earlySlew',p.legacyEarlySlew,'slowSlew',p.legacySlowSlew, ...
    'regulateAtS',Inf,'regulateSlew',.30);
if strcmp(row.variant,'preload_launch')
    result.earlySlew = p.preloadSlew;
    result.slowSlew = p.preloadSlew;
end
end

function input = simulation(model,cfg)
input = Simulink.SimulationInput(model);
input = input.setVariable('launch',cfg,'Workspace',model);
end

function time = firstThreshold(output,threshold)
sample = find(output.Data(:)>=threshold,1);
assert(~isempty(sample),'The acquisition ramp did not reach the threshold.');
time = output.Time(sample);
end
