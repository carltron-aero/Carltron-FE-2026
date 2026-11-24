function score = runRecordedLocalization(study,out)
% Replay actual sensor and control timing with no optical reference as input.
arguments
    study (1,1) string = string(fileparts(mfilename('fullpath')))
    out (1,1) string = fullfile(study,"results")
end
if ~isfolder(out), mkdir(out); end
cfg=Simulink.fileGenControl('getConfig');
cfgCleanup=onCleanup(@()Simulink.fileGenControl('setConfig','config',cfg,'keepPreviousPath',true));
Simulink.fileGenControl('set','CacheFolder',tempname,'CodeGenFolder',tempname,'createDir',true);
fixture=jsondecode(fileread(fullfile(study,"mission-inputs.json")));
values=zeros(0,12);
meta=cell(0,12); coverage=cell(0,4);
for run=reshape(fixture.runs,1,[])
    [r,m,miss]=prepare(run);
    values=[values;r]; %#ok<AGROW>
    meta=[meta;m]; %#ok<AGROW>
    coverage(end+1,:)={string(run.run),size(run.ticks,1),size(r,1),miss}; %#ok<AGROW>
end
model=buildModel(values,out);
closeModel=onCleanup(@()close_system(model,0));
outputs=sim(model);
a=squeeze(outputs.predictions.Data)';
assert(isequal(size(a),[size(values,1) 9]));
for i=1:size(a,1)
    expected=propagateRecordedAnchor(values(i,:)');
    assert(max(abs(a(i,:)'-expected))<1e-10);
end
columns=["holdX","holdY","holdYaw","lateX","lateY","lateYaw","nativeX","nativeY","nativeYaw"];
context=cell2table(meta,VariableNames=["run","evaluationS","poseS","localSampleS","mapEpochS","mapCompletedS", ...
    "scanIndex","mapResidualMm","liveX","liveY","liveYaw","targetMps"]);
forecasts=[context array2table(a,VariableNames=columns)];
writetable(forecasts,fullfile(out,"estimates.csv"));
writetable(cell2table(coverage,VariableNames=["run","fastTicks","matchedTicks","exclusionCounts"]),fullfile(out,"coverage.csv"));
% Read camera data only after the Simulink outputs have been written.
optical=jsondecode(fileread(fullfile(study,"optical-reference.json")));
score=scoreCameras(forecasts,optical,out);
end

function [inputs,meta,text] = prepare(run)
otos=run.local(run.local(:,6)==1,:);
otos(:,4)=unwrap(otos(:,4));
ticks=run.ticks;
a=run.anchors;
inputs=zeros(size(ticks,1),12); meta=cell(size(ticks,1),12);
reasons=zeros(1,4); n=0;
midHistory=interp1(otos(:,1),otos(:,2:4),a(:,1));
lateTime=min(a(:,2),a(:,1)+.034);
lateHistory=interp1(otos(:,1),otos(:,2:4),lateTime);
maxGap=.022;
for i=1:size(ticks,1)
    r=ticks(i,:);
    publication=find(a(:,3)<=r(1),1,'last');
    if isempty(publication) || r(1)-a(publication,1)>.20 || ~a(publication,9)
        reasons(1)=reasons(1)+1; continue
    end
    anchor=a(publication,:);
    local=find(abs(otos(:,1)-r(3))<=.000003,1,'last');
    if isempty(local) || abs(r(3)-r(2))>.000003
        reasons(2)=reasons(2)+1; continue
    end
    lo=find(otos(:,1)<=anchor(1),1,'last');
    if isempty(lo) || local<=lo || any(diff(otos(lo:local,1))>maxGap) || ...
            lateTime(publication)>r(3) || any(~isfinite([midHistory(publication,:) lateHistory(publication,:)]))
        reasons(3)=reasons(3)+1; continue
    end
    % Exclude a fully missing/rejected optical-flow interval; retain the
    % warning runs and report the coverage lost before/after the warning.
    if any(bitand(uint16(otos(lo:local,5)),uint16(128))~=0)
        reasons(4)=reasons(4)+1; continue
    end
    assert(anchor(1)<=lateTime(publication) && anchor(2)<=anchor(3) && anchor(3)<=r(1) && r(3)<=r(1));
    n=n+1;
    inputs(n,:)=[anchor(4:6),otos(local,2:4),lateHistory(publication,:),midHistory(publication,:)];
    meta(n,:)={string(run.run),r(1),r(2),r(3),anchor(1),anchor(3),anchor(7),anchor(8),r(4),r(5),r(6),r(7)};
end
inputs=inputs(1:n,:); meta=meta(1:n,:);
text=string(sprintf('anchor=%d; recorded source=%d; odometry coverage=%d; status=%d',reasons));
end

function model=buildModel(matrix,out)
model='carltron_recorded_localization';
load_system('simulink'); assert(~bdIsLoaded(model));
new_system(model); cleanup=onCleanup(@()close_system(model,0));
mw=get_param(model,'ModelWorkspace');
assignin(mw,'steeringTicks',[(0:size(matrix,1)-1)' matrix]);
set_param(model,'Solver','FixedStepDiscrete','FixedStep','1','StopTime',num2str(size(matrix,1)-1),'ReturnWorkspaceOutputs','on');
add_block('simulink/Sources/From Workspace',[model '/Logged anchors and odometry'], ...
    'Position',[55 149 237 200],'VariableName','steeringTicks','Interpolate','off','SampleTime','1', ...
    'OutputAfterFinalValue','Holding final value');
f=[model '/Hold and two timestamp alignments'];
add_block('simulink/User-Defined Functions/MATLAB Function',f,'Position',[307 126 553 220]);
chart=find(sfroot,'-isa','Stateflow.EMChart','Path',f);
chart.Script=fileread(fullfile(fileparts(mfilename('fullpath')),"propagateRecordedAnchor.m"));
add_block('simulink/Sinks/To Workspace',[model '/Pose predictions'], ...
    'Position',[648 149 806 200],'VariableName','predictions','SaveFormat','Timeseries');
add_line(model,'Logged anchors and odometry/1','Hold and two timestamp alignments/1','autorouting','on');
add_line(model,'Hold and two timestamp alignments/1','Pose predictions/1','autorouting','on');
note=Simulink.Annotation(model,'One step per qualified recorded steering tick. The absolute map fit and release time are shared.');
note.Position=[48 22 850 72];
note=Simulink.Annotation(model,'Outputs hold the fit, propagate from midpoint + 34 ms, and propagate from the physical beam midpoint.');
note.Position=[48 272 850 312];
file=fullfile(out,model+".slx");
save_system(model,file); clear cleanup
load_system(file);
end

function summary=scoreCameras(f,reference,out)
scores=cell(0,12);
for r=reshape(reference,1,[])
    trace=f(f.run==string(r.run),:);
    for cam=reshape(r.cameras,1,[])
        frames=cam.poses;
        for shift=[-10,0,10]
            for i=1:size(frames,1)
                t=frames(i,1)+shift*.001;
                if t<trace.poseS(1) || t>trace.poseS(end),continue;end
                [err,ix]=min(abs(trace.poseS-t));
                if err>.022,continue;end
                one=trace(ix,:);
                p=frames(i,2:3);
                distances=1000*vecnorm([one.holdX one.holdY;one.lateX one.lateY;one.nativeX one.nativeY;one.liveX one.liveY]-p,2,2);
                yaw=atan2(sin(one.nativeYaw-frames(i,4)),cos(one.nativeYaw-frames(i,4)));
                scores(end+1,:)={string(r.run),string(cam.camera),shift,frames(i,5),t,one.poseS, ...
                    distances(1),distances(2),distances(3),distances(4),abs(rad2deg(yaw)),1000*(one.evaluationS-one.mapEpochS)}; %#ok<AGROW>
            end
        end
    end
end
points=cell2table(scores,VariableNames=["run","camera","shiftMs","frame","opticalS","poseS","holdMm","lateMm", ...
    "midpointMm","liveMm","midpointYawDeg","mapAgeMs"]);
writetable(points,fullfile(out,"optical-frames.csv"));
rows=cell(0,13);
for run=unique(points.run)'
    for cam=unique(points.camera(points.run==run))'
        for shift=[-10 0 10]
            p=points(points.run==run & points.camera==cam & points.shiftMs==shift,:);
            numeric=[p.holdMm,p.lateMm,p.midpointMm,p.liveMm];
            med=median(numeric,1); q=prctile(numeric,95,1);
            rows(end+1,:)={run,cam,shift,height(p),med(1),med(2),med(3),med(4),q(1),q(2),q(3),q(4), ...
                mean(p.midpointMm<p.lateMm)}; %#ok<AGROW>
        end
    end
end
summary=cell2table(rows,VariableNames=["run","camera","shiftMs","frames","holdMedianMm", ...
    "lateMedianMm","midpointMedianMm","liveMedianMm","holdP95Mm","lateP95Mm","midpointP95Mm","liveP95Mm","midpointCloserFraction"]);
writetable(summary,fullfile(out,"localization-summary.csv"));
disp(summary(summary.shiftMs==0,:))
end
