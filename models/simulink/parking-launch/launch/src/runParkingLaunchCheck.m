function result = runParkingLaunchCheck(study, outputFile)
% Predict launch from first applied PWM and a duty threshold calibrated on OTOS.
arguments
    study (1,1) string
    outputFile (1,1) string = fullfile(study,'launch-reproduced.json')
end
data = jsondecode(fileread(fullfile(study,'data','launch-fixture.json')));
cases = data.cases;
training = strcmp({cases.variant},"motion_launch");
assert(nnz(training)==2);
observations = cell(numel(cases),1);
for i = 1:numel(cases)
    observations{i} = observe(cases(i));
end
rows = [observations{:}];
fit = struct('calibrationCycles',[rows(training).cycle], ...
    'thresholdDuty',median([rows(training).dutyAtOtosMotion]), ...
    'rampPerSecond',median([rows(training).earlyRampPerSecond]), ...
    'fixedDelayS',median([rows(training).otosMotionS]));
assert(fit.rampPerSecond > 0);
for i = 1:numel(rows)
    rows(i).predictedMotionS = rows(i).initialWriteS + ...
        max(0,fit.thresholdDuty-rows(i).initialDuty)/fit.rampPerSecond;
    rows(i).fixedPredictionS = fit.fixedDelayS;
    rows(i).opticalAbsErrorMs = 1000*abs(rows(i).predictedMotionS-rows(i).opticalMotionS);
    rows(i).fixedOpticalAbsErrorMs = 1000*abs(fit.fixedDelayS-rows(i).opticalMotionS);
end
evaluation = rows(~training);
offsetsMs = -35:35:35;
summary = table(offsetsMs',zeros(3,1),zeros(3,1), ...
    'VariableNames',{'opticalTimestampShiftMs','thresholdMedianAbsErrorMs','fixedMedianAbsErrorMs'});
for i = 1:height(summary)
    alignment = [evaluation.opticalMotionS]+offsetsMs(i)/1000;
    summary.thresholdMedianAbsErrorMs(i) = 1000*median(abs([evaluation.predictedMotionS]-alignment));
    summary.fixedMedianAbsErrorMs(i) = 1000*median(abs(fit.fixedDelayS-alignment));
end
pair = [1 2; 6 5];
pairs = cell(1,size(pair,1));
for i = 1:size(pair,1)
    a = rows(pair(i,1));
    b = rows(pair(i,2));
    assert(a.stagingOffsetMm == 0 && b.stagingOffsetMm == 0);
    pairs{i} = struct('baselineCycle',a.cycle,'preloadCycle',b.cycle, ...
        'opticalTimeSavedMs',1000*(a.opticalMotionS-b.opticalMotionS), ...
        'laneStopErrorChangeMm',b.laneStopErrorMm-a.laneStopErrorMm, ...
        'bayMouthClearanceChangeMm',b.bayMouthClearanceMm-a.bayMouthClearanceMm);
end
result = struct('run',data.run,'fit',fit,'results',rows,'matchedGeometryPairs',[pairs{:}], ...
    'timingSensitivity',table2struct(summary),'completed',nnz([rows.completed]), ...
    'contained',nnz([rows.contained]));
file = fopen(outputFile,'w','n','UTF-8');
assert(file>0,'Cannot open %s.',outputFile);
closeFile = onCleanup(@() fclose(file));
fprintf(file,'%s\n',jsonencode(result,'PrettyPrint',true));
end

function row = observe(input)
otos = input.otos;
pre = otos(:,1)>=-.14 & otos(:,1)<0;
ref = median(otos(pre,2:3),1);
h = atan2d(mean(sind(otos(pre,4))),mean(cosd(otos(pre,4))));
direction = [cosd(h); sind(h)];
nativeProgress = (otos(:,2:3) - ref)*direction;
nativeSpeed = otos(:,5:6)*direction;
moving = nativeSpeed>.022;
index = find(moving(1:end-3)&moving(2:end-2)&moving(3:end-1)&moving(4:end) & ...
    nativeProgress(1:end-3)>=.003 & otos(1:end-3,1)>=0 & ...
    otos(4:end,1)-otos(1:end-3,1)<=.04,1);
assert(~isempty(index));
otosMotion = otos(index,1);

opt = input.optical;
rest = median(opt(opt(:,1)<0,2:3),1);
opticalProgress = (opt(:,2:3)-rest)*[cos(input.lane(3)); sin(input.lane(3))];
opticalIndex = find(opt(:,1)>=0 & opticalProgress>=5,1);
assert(~isempty(opticalIndex));

duty = input.applied;
positive = find(duty(:,1)>=0 & duty(:,2)>0,1);
first = duty(positive,:);
early = duty(:,1)>=first(1) & duty(:,1)<=first(1)+.080 & duty(:,2)>0;
assert(nnz(early)>=4 && first(1)+.080 < otosMotion);
slew = polyfit(duty(early,1),duty(early,2),1);
current = find(duty(:,1)<=otosMotion,1,'last');
row = struct('cycle',input.cycle,'variant',input.variant,'stagingOffsetMm',1000*input.stagingOffsetM, ...
    'initialWriteS',first(1),'initialDuty',first(2),'earlyRampPerSecond',slew(1), ...
    'otosMotionS',otosMotion,'dutyAtOtosMotion',duty(current,2), ...
    'opticalMotionS',opt(opticalIndex,1),'laneStopErrorMm',1000*norm(input.settled-input.lane(1:2)), ...
    'bayMouthClearanceMm',1000*input.bayMouthClearanceM,'completed',input.completed,'contained',input.contained);
end
