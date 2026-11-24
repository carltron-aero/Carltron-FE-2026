function result = runParkingLaunchTransfer(study, prior, outputFile)
% Carry the existing duty threshold into a different launch policy.
arguments
    study (1,1) string
    prior (1,1) string
    outputFile (1,1) string = fullfile(study,"transfer-reproduced.json")
end
data = jsondecode(fileread(fullfile(study,"data","transfer-fixture.json")));
old = jsondecode(fileread(fullfile(prior,"launch-results.json")));
assert(strcmp(old.run,"parking-precision-cc212b8e4d32"));
threshold = old.fit.thresholdDuty;
policy = data.policy;
splitDuty = policy.legacyTransitionDuty;
assert(threshold > splitDuty);
observations = cell(numel(data.attempts),1);
for i = 1:numel(data.attempts)
    a = data.attempts(i);
    command = a.command;
    assert(command(1,1)==0 && all(diff(command(:,1))>0));
    initialDuty = command(1,2);
    naive = max(0,threshold-initialDuty)/old.fit.rampPerSecond;
    if strcmp(a.variant,"baseline")
        policyEstimate = max(0,splitDuty-initialDuty)/policy.legacyEarlySlew + ...
            max(0,threshold-max(splitDuty,initialDuty))/policy.legacySlowSlew;
    else
        policyEstimate = max(0,threshold-initialDuty)/policy.preloadSlew;
    end
    opticalOnset = opticalMotion(a.optical,a.laneHeadingRad);
    onboardProgress = (command(:,3:4)-command(1,3:4))*[cos(a.initialHeadingRad);sin(a.initialHeadingRad)];
    moved = onboardProgress >= .005;
    confirm = moved(1:end-2) & moved(2:end-1) & moved(3:end) & ...
        command(3:end,1)-command(1:end-2,1)<=.085;
    assert(any(confirm));
    onboardOnset = command(find(confirm,1),1);
    regulation = find(command(:,5)==1,1);
    assert(~isempty(regulation));
    observedCrossing = find(command(:,2)>=threshold,1);
    assert(~isempty(observedCrossing));
    observations{i} = struct('slot',a.slot,'pair',a.pair,'laneCm',a.laneCm, ...
        'version',a.version,'run',a.run,'variant',a.variant,'initialCommandDuty',initialDuty, ...
        'opticalMotionS',opticalOnset,'onboardMotionS',onboardOnset, ...
        'fixedRampPredictionS',naive,'policyPredictionS',policyEstimate, ...
        'observedCommandThresholdCrossingS',command(observedCrossing,1), ...
        'firstRegulateCommandS',command(regulation,1),'regulationEntryDuty',command(regulation,2), ...
        'completed',a.completed,'contained',a.contained);
end

results = [observations{:}];
slots = [results.slot];
seen = unique(slots,"stable");
scheduled = [data.plan.slot];
first = arrayfun(@(slot) find(slots==slot,1),seen);
variants = string({results.variant});
baseline = variants=="baseline";
offsets = [-35 0 35];
summary = cell(numel(offsets),1);
for j = 1:numel(offsets)
    summary{j} = struct('opticalShiftMs',offsets(j), ...
        'allAttempts',scores(results,offsets(j)), ...
        'firstAttempts',scores(results(first),offsets(j)), ...
        'baseline',scores(results(baseline),offsets(j)), ...
        'preload',scores(results(~baseline),offsets(j)));
end
pairs = cell(1,numel(seen)/2);
for pair = 1:numel(pairs)
    records = results(first([results(first).pair]==pair));
    a = records(strcmp({records.variant},"baseline"));
    b = records(strcmp({records.variant},"preload_launch"));
    assert(isscalar(a) && isscalar(b) && a.laneCm==b.laneCm);
    pairs{pair} = struct('pair',pair,'laneCm',a.laneCm, ...
        'baselineSlot',a.slot,'preloadSlot',b.slot, ...
        'baselineS',a.opticalMotionS,'preloadS',b.opticalMotionS, ...
        'timeSavedMs',1000*(a.opticalMotionS-b.opticalMotionS), ...
        'baselineCompleted',a.completed,'preloadCompleted',b.completed);
end
result = struct('sourceThresholdDuty',threshold,'sourceRun',old.run,'cases',results, ...
    'timingSensitivity',[summary{:}],'firstAttemptPairs',[pairs{:}], ...
    'unstartedSlots',setdiff(scheduled,seen),'completedAttempts',nnz([results.completed]), ...
    'scheduledSlots',numel(scheduled),'startedSlots',numel(seen));
file = fopen(outputFile,'w','n','UTF-8');
assert(file>0,'Cannot open %s.',outputFile);
closeFile = onCleanup(@()fclose(file));
fprintf(file,'%s\n',jsonencode(result,'PrettyPrint',true));
end

function onset = opticalMotion(optical,heading)
assert(all(diff(optical(:,1))>0));
quiet = optical(:,1) >= -.25 & optical(:,1)<-.025;
assert(nnz(quiet)>=4);
origin = median(optical(quiet,2:3),1);
motion = (optical(:,2:3)-origin)*[cos(heading);sin(heading)];
crossing = optical(1:end-1,1)>=0 & motion(1:end-1)>=5 & motion(2:end)>=5 & ...
    diff(optical(:,1))<=.10;
assert(any(crossing));
onset = optical(find(crossing,1),1);
end

function row = scores(cases,shift)
truth = [cases.opticalMotionS]+shift/1000;
original = [cases.fixedRampPredictionS]-truth;
updated = [cases.policyPredictionS]-truth;
row = struct('attempts',numel(cases), ...
    'fixedRampMedianAbsErrorMs',1000*median(abs(original)), ...
    'policyMedianAbsErrorMs',1000*median(abs(updated)), ...
    'fixedRampLargestAbsErrorMs',1000*max(abs(original)), ...
    'policyLargestAbsErrorMs',1000*max(abs(updated)), ...
    'closerWithPolicy',sum(abs(updated)<abs(original)));
end
