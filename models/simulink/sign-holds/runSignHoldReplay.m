function report = runSignHoldReplay(folder,dest)
% Reproduce the archive replay with base MATLAB. No robot or online service.
arguments
    folder (1,1) string = string(fileparts(mfilename('fullpath')))
    dest (1,1) string = fullfile(folder,'reproduced')
end
if ~isfolder(dest), mkdir(dest); end
readData = @(name) jsondecode(fileread(fullfile(folder,name)));
inputs=readData("inputs.json");
fc=forecastSignHolds(inputs);
writetable(fc,fullfile(dest,"camera-forecasts.csv"));
gain=forecastExposureChecks(inputs);
% Only scoring can see the recorded controller outcomes.
truth=readData("outcomes.json");
admitted=readData("admitted-votes.json");
episodes=string({inputs.episode})';
assert(isequal(episodes,string({truth.episode})') && numel(unique(episodes))==numel(episodes));
[~,ix]=ismember(gain.Episode,episodes);
gain.RecordedGain=string({truth(ix).firstGainReason})';
gain.RecordedOutcome=string({truth(ix).source})';
gain.RecordedAttempt=arrayfun(@(t) scalar(t.attempt),truth(ix));
gain.RecordedAttempt=gain.RecordedAttempt(:);
gain.GainQualified=gain.RecordedOutcome~="" & (gain.RecordedAttempt==0 | gain.RecordedGain~="");
gain.RecordedGain(gain.RecordedAttempt==0 & gain.GainQualified)="none";
res=arrayfun(@(t) scalar(t.firstResolutionLo),truth(ix));
gain.MinLeadMs=res(:)-gain.ReadyMs;
writetable(gain,fullfile(dest,"exposure-comparison.csv"));
caseRows=cell(0,23);
for i=1:numel(truth)
    e=truth(i);
    source=string(e.source); attempt=scalar(e.attempt);
    eligible=source=="initial_window" && attempt==0 && ~e.rejected;
    expected="NO_MAJORITY";
    if eligible, expected=string(e.colour); end
    if source=="" || e.rejected, expected="UNSCORED"; end
    witnessed=""; witnessCount=NaN; witnessRead=NaN;
    for t=reshape(e.prefixTallies,1,[])
        r=t.tally(1); g=t.tally(2);
        if r>=6, witnessed="RED"; elseif g>=6, witnessed="GREEN";
        elseif max(r,g)+10-t.count<6, witnessed="NO_MAJORITY"; end
        if witnessed~="", witnessCount=t.count; witnessRead=t.read; break; end
    end
    rows=fc(fc.Episode==episodes(i),:);
    for k=1:height(rows)
        f=rows(k,:);
        err=f.WindowReadyMs-mean([scalar(e.startLo),scalar(e.startHi)]);
        caseRows(end+1,:)={episodes(i),string(inputs(i).run),f.OnsetShiftMs,f.Model,source, ...
            attempt,eligible,f.ForecastColour,string(e.colour),f.WindowReadyMs,err, ...
            strlength(f.LastCameraId)>0 && f.LastCameraId==string(e.lastId),logical(e.rejected), ...
            expected,f.Prefix,f.PrefixCount,f.PrefixReadyMs,scalar(e.firstResolutionLo), ...
            scalar(e.firstResolutionHi),scalar(e.firstResolutionLo)-f.PrefixReadyMs, ...
            witnessed,witnessCount,scalar(e.firstResolutionLo)-witnessRead}; %#ok<AGROW>
    end
end
caseTable=cell2table(caseRows,VariableNames=["Episode","Run","OnsetShiftMs","Model","RecordedSource","Attempt", ...
    "FirstAttemptInitial","ForecastColour","RecordedColour","WindowReadyMs","TimingErrorMs","SameLastId","Rejected", ...
    "FirstWindowReference","PrefixForecast","PrefixCount","PrefixReadyMs","ResolutionLoMs","ResolutionHiMs","MinLeadMs", ...
    "PlannerTallyVerdict","PlannerTallyCount","PlannerMinLeadMs"]);
writetable(caseTable,fullfile(dest,"decision-comparison.csv"));
voteRows=cell(0,20);
for v=reshape(admitted,1,[])
    idx=find(episodes==string(v.episode)); assert(isscalar(idx));
    workers=inputs(idx).workers;
    k=find(workers(:,1)>=v.logged,1);
    next=NaN; extra=NaN;
    if ~isempty(k)
        next=workers(k,2);
        if k<size(workers,1), extra=workers(k+1,2); end
    end
    start=(v.startLo+v.startHi)/2;
    readyLow=NaN; readyHigh=NaN; oldest=NaN; youngest=NaN;
    if ~isempty(v.offset)
        readyLow=v.ready-v.exposure+v.offset(1);
        readyHigh=v.ready-v.exposure+v.offset(2);
        youngest=v.startLo-v.exposure+v.offset(1);
        oldest=v.read+.001-v.exposure+v.offset(2);
    end
    voteRows(end+1,:)={string(v.episode),string(inputs(idx).run),string(v.id),v.attempt,logical(v.terminal), ...
        v.batch,v.queryAge,v.ready,v.logged,next,extra,v.startLo,v.startHi,v.read,start, ...
        readyLow,readyHigh,youngest,oldest,ageClass(youngest,oldest,150,5)}; %#ok<AGROW>
end
votes=cell2table(voteRows,VariableNames=["Episode","Run","CameraId","Attempt","Terminal","BatchLastOf", ...
    "FrameMinusQueryMs","CameraReadyMs","CameraLoggedMs","NextWorkerMs","ExtraWorkerMs","CommandLoMs", ...
    "CommandHiMs","DriveReadMs","CommandMidMs","ReadyAgeLowMs","ReadyAgeHighMs","UseAgeLowMs", ...
    "UseAgeHighMs","UseClass150Stress"]);
assert(numel(unique(votes.Episode+"|"+votes.CameraId))==height(votes));
writetable(votes,fullfile(dest,"vote-timeline.csv"));
train=startsWith(votes.Run,"2026-06-14"); test=startsWith(votes.Run,"2026-06-15");
assert(all(xor(train,test)));
% Equal weighting of runs when fitting a fixed lag. Compare on the same
% IDs for which all three event timings exist, so missing windows cannot help.
paired=all(isfinite([votes.NextWorkerMs,votes.ExtraWorkerMs]),2);
train=train & paired; test=test & paired;
readyLag=runMedian(votes.CommandMidMs(train)-votes.CameraReadyMs(train),votes.Run(train));
workerLag=runMedian(votes.CommandMidMs(train)-votes.NextWorkerMs(train),votes.Run(train));
pred=[votes.CameraReadyMs,votes.CameraReadyMs+max(0,readyLag),votes.NextWorkerMs,votes.ExtraWorkerMs];
names=["Result ready","Result plus fixed lag","Next worker update","One extra update"];
stats=cell(numel(names),7);
perRun=cell(0,4);
for j=1:numel(names)
    error=pred(test,j)-votes.CommandMidMs(test); absError=abs(error);
    runs=votes.Run(test); macro=runMedian(absError,runs);
    stats(j,:)={names(j),numel(error),numel(unique(runs)),median(error),median(absError),macro, ...
        prctile(absError,90)};
    for r=unique(runs)'
        local=error(runs==r);
        perRun(end+1,:)={r,names(j),numel(local),median(abs(local))}; %#ok<AGROW>
    end
end
timings=cell2table(stats,VariableNames=["Model","NamedVotes","Runs","MedianSignedErrorMs", ...
    "MedianAbsErrorMs","MedianOfRunMedianAbsErrorMs","P90AbsErrorMs"]);
writetable(timings,fullfile(dest,"timing-comparison.csv"));
writetable(cell2table(perRun,VariableNames=["Run","Model","NamedVotes","MedianAbsErrorMs"]), ...
    fullfile(dest,"timing-by-run.csv"));
thresholds=cell(0,10);
for limit=[100 125 150 175 200]
    for widen=[0 5]
        kind=ageClass(votes.UseAgeLowMs,votes.UseAgeHighMs,limit,widen);
        atReady=ageClass(votes.ReadyAgeLowMs,votes.ReadyAgeHighMs,limit,widen);
        late=kind=="expired";
        thresholds(end+1,:)={limit,widen,sum(kind=="fresh"),sum(late),sum(kind=="ambiguous"), ...
            sum(kind=="unscored"),sum(late & atReady=="fresh"),numel(unique(votes.Episode(late))), ...
            sum(late & votes.Terminal),sum(late & abs(votes.FrameMinusQueryMs)<=150)}; %#ok<AGROW>
    end
end
writetable(cell2table(thresholds,VariableNames=["AgeLimitMs","ClockStressMs","Fresh","Expired", ...
    "Ambiguous","Unscored","FreshAtResultExpiredAtUse","HoldsWithExpired","TerminalExpired", ...
    "ExpiredWithinQueryAge150"]),fullfile(dest,"freshness-sensitivity.csv"));
report=struct("holds",numel(inputs),"runs",numel(unique(string({inputs.run}))),"namedAdmittedVotes", ...
    height(votes),"trainingVotes",nnz(train),"testVotes",nnz(test),"unpairedTimingRows",nnz(~paired), ...
    "resultLagMs",readyLag,"workerLagMs",workerLag,"clockQualified",nnz(isfinite(votes.UseAgeLowMs)), ...
    "clockQualifiedHolds",numel(unique(votes.Episode(isfinite(votes.UseAgeLowMs)))),"matlab",version("-release"));
fid=fopen(fullfile(dest,"summary.json"),"w"); assert(fid>=0); cleaner=onCleanup(@()fclose(fid));
fprintf(fid,'%s\n',jsonencode(report,PrettyPrint=true));
disp(report); disp(timings)
end

function x=scalar(x)
if isempty(x), x=NaN; end
end

function value=runMedian(x,runs)
names=unique(runs);
value=median(arrayfun(@(r) median(x(runs==r)),names));
end

function out=ageClass(lo,hi,limit,widen)
out=repmat("ambiguous",size(lo));
out(~isfinite(lo) | ~isfinite(hi))="unscored";
out(lo-widen>=0 & hi+widen<=limit)="fresh";
out(lo-widen>limit)="expired";
end
