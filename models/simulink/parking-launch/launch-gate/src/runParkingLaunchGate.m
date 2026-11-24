function report = runParkingLaunchGate(parking,outputFile)
% Replay first launch qualification on archived onboard position estimates.
arguments
    parking (1,1) string
    outputFile (1,1) string = ""
end
fixture = jsondecode(fileread(fullfile(parking,"launch-gate","data","gate-fixture.json")));
transferPath = fullfile(parking,"launch-transfer","data","transfer-fixture.json");
transfer = jsondecode(fileread(transferPath));
assert(strcmp(fixture.schema,'carltron-parking-launch-gate-v1'));
assert(numel(fixture.attempts)==numel(transfer.attempts));

offsets = [-0.10 0 0.10];
cases = cell(1,numel(fixture.attempts));
for i = 1:numel(fixture.attempts)
    recorded = transfer.attempts(i);
    input = fixture.attempts(i);
    assert(strcmp(recorded.run,input.run) && recorded.slot==input.slot && strcmp(recorded.variant,input.variant));
    rows = input.inputs;
    assert(all(isfinite(rows),'all') && all(diff(rows(:,1))>0) && all(diff(rows(:,2))>=0));
    assert(isequal(rows(:,1),recorded.command(:,1)) && isequal(rows(:,3),recorded.command(:,3)));
    logged = find(recorded.command(:,5)==1,1);
    assert(~isempty(logged) && logged<size(rows,1));
    progressMm = 1000*(rows(1,3)-rows(:,3));
    speed = rows(:,5).*cos(rows(:,4)) + rows(:,6).*sin(rows(:,4));
    opticalMs = opticalCrossing(recorded.optical,recorded.laneHeadingRad);
    loggedMs = 1000*rows(logged,1);
    caseResult = struct('run',input.run,'slot',input.slot,'variant',input.variant, ...
        'completed',recorded.completed,'loggedSwitchMs',loggedMs,'dutyAtSwitchPct',100*recorded.command(logged,2), ...
        'optical5MmMs',opticalMs,'opticalMinusSwitchMs',opticalMs-loggedMs, ...
        'baselineReplay',[]);
    if strcmp(input.variant,'baseline')
        fresh = [true; diff(rows(:,2))>0];
        singleMs = zeros(size(offsets));
        twoPoseMs = zeros(size(offsets));
        for j = 1:numel(offsets)
            qualifies = speed>0.010 & progressMm+offsets(j)>0.50;
            first = find(qualifies,1);
            assert(~isempty(first),'First qualifying row missing.');
            singleMs(j) = 1000*rows(first,1);
            freshIndex = find(fresh);
            qualifiesFresh = qualifies(freshIndex);
            secondPosition = find(qualifiesFresh(1:end-1) & qualifiesFresh(2:end),1)+1;
            assert(~isempty(secondPosition),'Second qualifying pose missing.');
            twoPoseMs(j) = 1000*rows(freshIndex(secondPosition),1);
        end
        caseResult.baselineReplay = struct('originPerturbationMm',offsets,'oneTickMs',singleMs, ...
            'twoFreshPosesMs',twoPoseMs,'twoPoseDelayMs',twoPoseMs-loggedMs, ...
            'reportedProgressFromFirstTickMm',progressMm(logged), ...
            'speedAtSwitchMps',speed(logged),'speedNextTickMps',speed(logged+1), ...
            'firstVelocityThresholdMs',1000*rows(find(speed>0.010,1),1));
    end
    cases{i} = caseResult;
end
cases = [cases{:}];
baselines = cases(strcmp({cases.variant},'baseline'));
matches = arrayfun(@(c) all(abs(c.baselineReplay.oneTickMs-c.loggedSwitchMs)<1e-7),baselines);
report = struct('schema','carltron-parking-launch-gate-results-v1','laterAttempts',numel(cases), ...
    'baselineAttempts',numel(baselines),'baselineMatchesAcrossOriginPerturbations',nnz(matches), ...
    'opticalThresholdMm',5,'opticalConsecutiveFrames',2,'opticalTimestampPerturbationMs',35, ...
    'cases',cases);
if strlength(outputFile)>0
    file = fopen(outputFile,'w','n','UTF-8');
    assert(file>=0,'Cannot open %s.',outputFile);
    closeFile = onCleanup(@()fclose(file));
    fprintf(file,'%s\n',jsonencode(report,PrettyPrint=true));
end
end

function timeMs = opticalCrossing(rows,heading)
stationary = rows(:,1)>=-.25 & rows(:,1)<-.025;
assert(nnz(stationary)>=4 && all(diff(rows(:,1))>0));
origin = median(rows(stationary,2:3),1);
progress = (rows(:,2:3)-origin)*[cos(heading);sin(heading)];
passed = rows(:,1)>=0 & progress>=5;
first = find(passed(1:end-1) & passed(2:end) & diff(rows(:,1))<=.10,1);
assert(~isempty(first),'Optical crossing missing.');
timeMs = 1000*rows(first,1);
end
