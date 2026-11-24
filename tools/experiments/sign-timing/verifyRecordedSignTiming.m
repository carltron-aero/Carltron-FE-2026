function result = verifyRecordedSignTiming(reportFile)
% Recompute the archived timing and scan-pair counts from the packaged records.
arguments
    reportFile (1,1) string
end
report = jsondecode(fileread(reportFile));
observations = report.observations;
cfg = report.scanProxySettings;
coverage = false(numel(observations),2);
for i = 1:numel(observations)
    row = observations(i);
    first = row.firstDriveSampleAfterResultT;
    issued = rawPair(row.scansAroundResult, first, cfg);
    rechecked = rawPair(row.scansAroundResult, first+cfg.recheckS, cfg);
    assert(isequal(issued(:),string(row.matchingScansAtFirstSample(:))),row.runId);
    assert(isequal(rechecked(:),string(row.matchingScans50msAfterFirstSample(:))),row.runId);
    coverage(i,:) = [~isempty(issued), ~isempty(rechecked)];
end
transitions = [sum(all(coverage,2)) sum(coverage(:,1)&~coverage(:,2)) ...
    sum(~coverage(:,1)&coverage(:,2)) sum(all(~coverage,2))];
expected = report.matched;
assert(isequal(transitions(1:3), ...
    [expected.pairedAtBoth expected.pairedOnlyAtFirstSample expected.pairedOnly50msLater]));
request = median(1000*([observations.resultT]-[observations.requestT]));
confirmation = median(1000*([observations.confirmationLoggedT]-[observations.resultT]));
assert(abs(request-expected.requestToResultMs.median)<1e-8);
assert(abs(confirmation-expected.resultToConfirmationMs.median)<1e-8);
result = struct('decisions',numel(observations),'sameSlotPairCounts',transitions, ...
    'requestToResultMedianMs',request,'resultToConfirmationMedianMs',confirmation);
end

function ids = rawPair(scans,t,cfg)
ids = strings(0,1);
if isempty(scans)
    return
end
acquired = [scans.scanMidT];
witnessed = [scans.bothLogsT];
scans = scans(witnessed<=t & acquired<=t & acquired>=t-cfg.historyS);
if numel(scans)<2
    return
end
[times,indices] = unique([scans.scanMidT],'last');
if numel(times)>=2 && times(end)>=t-cfg.maxAgeS
    ids = string({scans(indices(end-1:end)).scanId});
end
end
