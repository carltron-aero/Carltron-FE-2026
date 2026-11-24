function report = runOpticalBrakeCheck(study, brake, output)
% Score the archived forecasts using a separate rear-axle position stream.
arguments
    study (1,1) string
    brake (1,1) string
    output (1,1) string = fullfile(study,'optical-brake-check-reproduced.json')
end
data = jsondecode(fileread(fullfile(study,'data','optical-brake-holdout.json')));
assert(strcmp(data.schema,'carltron-optical-brake-holdout-v1'));
prediction = readtable(fullfile(brake,'results','brake-predictions.csv'));
fit = jsondecode(fileread(fullfile(brake,'results','brake-scores.json')));
offsets = data.referenceQueryOffsetsMs(:)';
observations = data.observations;
count = numel(observations);
optical = nan(count,numel(offsets));
rolling = nan(count,1);
fitted = nan(count,1);
cases = struct([]);
for index = 1:count
    stop = observations(index);
    trace = prediction(prediction.caseId==stop.id,:);
    time = trace.repeatedTimeS;
    assert(numel(time)==25 && time(1)==0 && abs(time(end)-data.horizonMs/1000)<1e-10);
    assert(all(diff(time)>0) && abs(trace.measured(1)-stop.startMps)<1e-12);
    rolling(index) = 1000*trapz(time,trace.rollingModelMps);
    fitted(index) = 1000*trapz(time,trace.fullBrakeModelMps);
    reasons = strings(size(offsets));
    for offsetIndex = 1:numel(offsets)
        [optical(index,offsetIndex),reasons(offsetIndex)] = opticalDistance(stop,offsets(offsetIndex),data);
    end
    cases(index).id = stop.id; %#ok<AGROW>
    cases(index).campaign = stop.campaign;
    cases(index).cycle = stop.cycle;
    cases(index).startMps = stop.startMps;
    cases(index).rollingTravelMm = rolling(index);
    cases(index).fittedTravelMm = fitted(index);
    cases(index).otosTravelMm = 1000*trapz(time,max(trace.measured,0));
    cases(index).opticalTravelByOffsetMm = optical(index,:);
    cases(index).qualificationByOffset = reasons;
end
center = offsets==0;
assert(sum(center)==1);
speed = [cases.startMps]';
inRange = speed>=fit.fitSpeedRangeMps(1) & speed<=fit.fitSpeedRangeMps(2);
common = inRange & all(isfinite(optical),2);
summary = struct([]);
for i = 1:numel(offsets)
    eligible = inRange & isfinite(optical(:,i));
    summary(i).referenceOffsetMs = offsets(i); %#ok<AGROW>
    summary(i).qualifiedInRange = grade(eligible,optical(:,i),rolling,fitted);
    summary(i).commonInRange = grade(common,optical(:,i),rolling,fitted);
end
report = struct('schema','carltron-optical-brake-comparison-v1','matlabRelease',version('-release'), ...
    'casesConsidered',count,'caseIdsOutsideFitSpeed',[cases(~inRange).id], ...
    'qualifiedIdsAtZeroOffset',[cases(isfinite(optical(:,center))).id], ...
    'commonInRangeIds',[cases(common).id], 'summary',summary,'cases',cases);
file = fopen(output,'w','n','UTF-8');
assert(file>0,'Cannot open the result path.');
closeFile = onCleanup(@()fclose(file)); %#ok<NASGU>
fprintf(file,'%s\n',jsonencode(report,'PrettyPrint',true));
end

function [distance,reason] = opticalDistance(stop,offset,data)
distance = NaN;
if stop.replayMissing
    reason = "missing_matched_replay";
    return
end
if numel(stop.frames)<data.minimumPositionSamples
    reason = "insufficient_positions";
    return
end
frames = stop.frames;
times = [frames.relativeMs];
assert(all(diff(times)>0),'Expected strictly increasing Camera 2 times.');
edges = offset+[0 data.horizonMs];
left = find(times<=edges(1),1,'last');
right = find(times>=edges(2),1,'first');
if isempty(left) || isempty(right)
    reason = "missing_endpoint_bracket";
    return
end
if right-left+1<data.minimumPositionSamples || max(diff(times(left:right)))>data.maxBracketGapMs
    reason = "camera_gap";
    return
end
subset = frames(left:right);
if numel(unique([subset.segment]))~=1 || numel(unique(string({subset.provenance})))~=1
    reason = "mixed_camera_segment_or_pose_provenance";
    return
end
xy = reshape([subset.xyMm],2,[])';
assert(size(xy,1)==numel(subset));
along = xy*[cos(stop.laneHeadingRad);sin(stop.laneHeadingRad)];
distance = diff(interp1(times(left:right),along,edges,'linear'));
reason = "qualified";
end

function result = grade(mask,observed,rolling,fitted)
before = abs(rolling(mask)-observed(mask));
after = abs(fitted(mask)-observed(mask));
result = struct('stops',sum(mask),'opticalMedianTravelMm',median(observed(mask)), ...
    'rollingMedianAbsoluteErrorMm',median(before),'fittedMedianAbsoluteErrorMm',median(after), ...
    'fittedLowerError',sum(after<before),'rollingLowerError',sum(before<after), ...
    'largestFittedUnderpredictionMm',max([0;observed(mask)-fitted(mask)]));
end
