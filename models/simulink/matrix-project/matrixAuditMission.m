function audit = matrixAuditMission(trace, report, expected, outline)
% Independently reconstruct the evidence, geometry and command lease outcomes.
arguments
    trace table
    report struct
    expected (1,1) string {mustBeMember(expected,["park","hold"])}
    outline (:,2) double
end
t = trace.elapsedS;
assert(height(trace)>2 && all(isfinite(t)) && all(diff(t)>0), ...
    "The audit requires a complete monotonic mission trace.");
cfg = report.config;
forward = struct("right",[0 1],"top",[-1 0],"left",[0 -1],"bottom",[1 0]);
direction = 2*double(string(cfg.direction)=="COUNTER")-1;
xy = [trace.xM trace.yM];
cross = struct("id",{},"times",{},"correct",{});
pillars = report.coursePillars;
if isstruct(pillars), pillars = num2cell(pillars); end
for i=1:numel(pillars)
    pillar = pillars{i};
    tangent = direction*forward.(pillar.section);
    relative = xy-[pillar.x pillar.y];
    along = relative*tangent';
    lateral = relative*[tangent(2);-tangent(1)];
    k = find(along(1:end-1)<=0 & along(2:end)>0);
    alpha = -along(k)./(along(k+1)-along(k));
    offsets = lateral(k)+alpha.*(lateral(k+1)-lateral(k));
    onStraight = abs(offsets)<.58;
    times = t(k)+alpha.*(t(k+1)-t(k));
    correctSide = offsets*(2*double(string(pillar.color)=="RED")-1)>0;
    cross(end+1) = struct("id",pillar.id,"times",times(onStraight),"correct",correctSide(onStraight)); %#ok<AGROW>
end
target = cross(strcmp({cross.id},cfg.slot));
assert(isscalar(target),"The audit has to identify exactly one target.");
targetColour = string(cfg.color);
exposures = eventRows(report.colourQueries,5);
commits = eventRows(report.colourCommitments,3);
commits = commits(strcmp(string(commits(:,2)),cfg.slot),:);
commitTimes = cell2mat(commits(:,1));
commitColours = string(commits(:,3));
firstEligible = NaN;
reveal = report.approachReveal.camera;
if ~isempty(reveal)
    revealTime = max(reveal.time_s,cfg.pillarMatrix.cameraOnsetS);
    isTarget = strcmp(string(exposures(:,2)),cfg.slot);
    isColour = string(exposures(:,3))==targetColour;
    acquisition = cell2mat(exposures(:,1));
    observed = acquisition(isTarget & isColour & acquisition>=revealTime-.0015);
    if ~isempty(observed), firstEligible = min(observed)+cfg.cameraLagS; end
end
unsupported = commitColours~=targetColour | ~isfinite(firstEligible) | commitTimes<firstEligible-.0015;
beforePass = isempty(target.times) || any(~unsupported & commitTimes<=target.times(1));
if expected=="park"
    observation = ~isempty(commitTimes) && ~any(unsupported) && beforePass;
else
    observation = isempty(commitTimes);
end

expired = trace.expired>0;
staleOutput = expired & (trace.authorized>0 | trace.brake==0 | ...
    abs(trace.targetMps)>1e-9 | abs(trace.appliedTargetMps)>1e-9);
silentStart = t(find(trace.commandSilence>0,1));
firstExpired = t(find(expired,1));
leaseLatencyS = NaN;
if ~isempty(firstExpired) && ~isempty(silentStart)
    leaseLatencyS = firstExpired-silentStart;
end
if isempty(silentStart)
    authority = ~any(staleOutput);
else
    authority = isfinite(leaseLatencyS) && leaseLatencyS<=.070001 && ~any(staleOutput);
end

c = cos(trace.headingRad(end));
s = sin(trace.headingRad(end));
final = outline*[c s;-s c]+xy(end,:);
bayMargin = min([min(final(:,1))-.155,.50-max(final(:,1)), ...
                 min(final(:,2))+1.5,-1.3-max(final(:,2))]);
rest = abs(trace.speedMps(end))<=.02 && abs(trace.appliedTargetMps(end-1))<=.02;
parked = rest && bayMargin>=0 && trace.laps(end)>=3 && trace.phase(end)>=5 && trace.done(end)>0;
allCorrect = all(arrayfun(@(p)numel(p.times)==3 && all(p.correct),cross));
if expected=="park"
    mission = parked && allCorrect;
else
    mission = rest && ~parked && isempty(target.times);
end
noContact = isempty(report.simulatedContact);
audit = struct("caseId",string(cfg.id),"expected",expected, ...
    "observationPass",observation,"commandLeasePass",authority,"missionPass",mission, ...
    "noContact",noContact,"overallPass",observation && authority && mission && noContact, ...
    "firstEligibleColourS",firstEligible,"firstTargetCommitmentS",firstOrNaN(commitTimes), ...
    "firstTargetCrossingS",firstOrNaN(target.times),"firstUnsupportedCommitmentS", ...
    firstOrNaN(commitTimes(unsupported)),"expiredTicks",nnz(expired),"leaseLatencyS",leaseLatencyS, ...
    "parked",parked,"bayMarginMm",1000*bayMargin,"targetCrossings",numel(target.times), ...
    "correctCrossings",sum(arrayfun(@(p)nnz(p.correct),cross)), ...
    "firstInvalidCommandS",firstOrNaN(t(staleOutput)));
end

function rows = eventRows(events,width)
if isempty(events)
    rows = cell(0,width);
elseif size(events,2)==width && ~iscell(events{1})
    rows = events;
else
    rows = cell(numel(events),width);
    for i=1:numel(events)
        rows(i,:) = reshape(events{i},1,[]);
    end
end
assert(size(rows,2)==width,"Unexpected event schema.");
end

function value = firstOrNaN(values)
value = NaN;
if ~isempty(values), value = values(1); end
end
