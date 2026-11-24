function report = runParkingLaunchSensitivity(parking,outputFile)
% Recompute matched optical launch times under alternative motion criteria.
arguments
    parking (1,1) string
    outputFile (1,1) string = ""
end
original = readJson(fullfile(parking,"launch","data","launch-fixture.json"));
originalScores = readJson(fullfile(parking,"launch","launch-results.json"));
transfer = readJson(fullfile(parking,"launch-transfer","data","transfer-fixture.json"));
transferScores = readJson(fullfile(parking,"launch-transfer","transfer-results.json"));
thresholds = [3 5 8 10];
offsets = [-35 0 35];
criteria = 1:2;
[baselineOffsets,preloadOffsets] = ndgrid(offsets,offsets);
differences = baselineOffsets(:)'-preloadOffsets(:)';
cases = cell(1,numel(originalScores.matchedGeometryPairs)+numel(transferScores.firstAttemptPairs));
for i = 1:numel(originalScores.matchedGeometryPairs)
    pair = originalScores.matchedGeometryPairs(i);
    baseline = original.cases([original.cases.cycle]==pair.baselineCycle);
    preload = original.cases([original.cases.cycle]==pair.preloadCycle);
    assert(isscalar(baseline) && isscalar(preload) && baseline.stagingOffsetM==0 && preload.stagingOffsetM==0);
    assert(strcmp(baseline.variant,'motion_launch') && strcmp(preload.variant,'preload_launch'));
    cases{i} = evaluate("v59",i,baseline.cycle,preload.cycle, ...
        projection(baseline.optical,baseline.lane(3),false), ...
        projection(preload.optical,preload.lane(3),false), ...
        thresholds,criteria,differences,1,baseline.completed,preload.completed);
    assert(abs(cases{i}.nominalSavingMs-pair.opticalTimeSavedMs)<1e-7);
end
for i = 1:numel(transferScores.firstAttemptPairs)
    pair = transferScores.firstAttemptPairs(i);
    baseline = transfer.attempts(find([transfer.attempts.slot]==pair.baselineSlot,1));
    preload = transfer.attempts(find([transfer.attempts.slot]==pair.preloadSlot,1));
    assert(strcmp(baseline.variant,'baseline') && strcmp(preload.variant,'preload_launch'));
    assert(baseline.pair==pair.pair && preload.pair==pair.pair && baseline.laneCm==preload.laneCm);
    cases{numel(originalScores.matchedGeometryPairs)+i} = evaluate("v73-v76",pair.pair, ...
        baseline.slot,preload.slot,projection(baseline.optical,baseline.laneHeadingRad,true), ...
        projection(preload.optical,preload.laneHeadingRad,true), ...
        thresholds,criteria,differences,2,baseline.completed,preload.completed);
    checked = cases{numel(originalScores.matchedGeometryPairs)+i};
    assert(abs(checked.nominalSavingMs-pair.timeSavedMs)<1e-7);
    assert(abs(checked.nominalBaselineMs-1000*pair.baselineS)<1e-7);
    assert(abs(checked.nominalPreloadMs-1000*pair.preloadS)<1e-7);
end
values = [cases{:}];
report = struct('schema','carltron-parking-launch-sensitivity-v1','matchedPairs',numel(values), ...
    'thresholdsMm',thresholds,'consecutiveFrames',criteria,'timestampPerturbationPerArmMs',offsets, ...
    'comparisons',numel(values)*numel(thresholds)*numel(criteria)*numel(differences), ...
    'minimumSavingAcrossTestedSettingsMs',min([values.perturbedMinimumSavingMs]),'pairs',values);
if strlength(outputFile)>0
    file = fopen(outputFile,'w','n','UTF-8');
    assert(file>=0,'Cannot open %s.',outputFile);
    cleanup = onCleanup(@()fclose(file));
    fprintf(file,'%s\n',jsonencode(report,PrettyPrint=true));
end
end

function progress = projection(raw,heading,laterWindow)
assert(all(diff(raw(:,1))>0));
quiet = raw(:,1)<0;
if laterWindow
    quiet = raw(:,1)>=-.25 & raw(:,1)<-.025;
end
assert(nnz(quiet)>=4);
origin = median(raw(quiet,2:3),1);
progress = [raw(:,1), (raw(:,2:3)-origin)*[cos(heading);sin(heading)]];
end

function pair = evaluate(campaign,number,baselineId,preloadId,baseline,preload, ...
    thresholds,criteria,shifts,nominalFrames,baselineCompleted,preloadCompleted)
cases = cell(1,numel(thresholds)*numel(criteria));
for i = 1:numel(thresholds)
    for j = 1:numel(criteria)
        baselineTime = 1000*crossing(baseline,thresholds(i),criteria(j));
        preloadTime = 1000*crossing(preload,thresholds(i),criteria(j));
        cases{(i-1)*numel(criteria)+j} = struct('thresholdMm',thresholds(i), ...
            'consecutiveFrames',criteria(j),'baselineMs',baselineTime, ...
            'preloadMs',preloadTime,'savingMs',baselineTime-preloadTime);
    end
end
observed = [cases{:}];
nominal = observed([observed.thresholdMm]==5 & [observed.consecutiveFrames]==nominalFrames);
perturbed = [observed.savingMs]'+shifts;
pair = struct('capture',campaign,'pair',number,'baselineCycleOrSlot',baselineId, ...
    'preloadCycleOrSlot',preloadId,'nominalBaselineMs',nominal.baselineMs,'nominalPreloadMs',nominal.preloadMs, ...
    'nominalSavingMs',nominal.savingMs,'unshiftedMinimumSavingMs',min([observed.savingMs]), ...
    'perturbedMinimumSavingMs',min(perturbed,[],'all'),'perturbedMaximumSavingMs',max(perturbed,[],'all'), ...
    'baselineCompleted',baselineCompleted,'preloadCompleted',preloadCompleted,'criteria',observed);
end

function time = crossing(values,threshold,count)
crossed = values(:,1)>=0 & values(:,2)>=threshold;
if count==2
    crossed = [crossed(1:end-1) & crossed(2:end) & diff(values(:,1))<=.10; false];
end
index = find(crossed,1);
assert(~isempty(index),'An optical crossing is missing from the recorded window.');
time = values(index,1);
end

function value = readJson(path)
value = jsondecode(fileread(path));
end
