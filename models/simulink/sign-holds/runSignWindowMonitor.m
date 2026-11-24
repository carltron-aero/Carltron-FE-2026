function report=runSignWindowMonitor(folder,dest)
% Build an editable, disconnected Simulink monitor and replay its inputs.
arguments
    folder (1,1) string = string(fileparts(mfilename('fullpath')))
    dest (1,1) string = fullfile(folder,"reproduced")
end
if ~isfolder(dest), mkdir(dest); end
oldConfig=Simulink.fileGenControl('getConfig');
restoreConfig=onCleanup(@()Simulink.fileGenControl('setConfig','config',oldConfig,'keepPreviousPath',true));
Simulink.fileGenControl('set','CacheFolder',tempname,'CodeGenFolder',tempname,'createDir',true);
data=jsondecode(fileread(fullfile(folder,"inputs.json")));
% Enumerate every possible first-window tally, including all shorter prefixes.
events=zeros(0,3); limits=zeros(0,4); cases=0;
for n=0:10
    for red=0:n
        for green=0:n-red
            labels=[ones(1,red),2*ones(1,green),3*ones(1,n-red-green)];
            row=[1 0 0; zeros(n,1) (1:n)' labels'];
            events=[events;row]; %#ok<AGROW>
            limits(end+1,:)=[size(events,1) n red green]; %#ok<AGROW>
            cases=cases+1;
        end
    end
end
% Signed raw camera outcomes determine the input order. The archived final
% decision and the controller tallies are never supplied to the block.
first=zeros(numel(data),1); last=first;
for i=1:numel(data)
    cam=data(i).camera;
    events(end+1,:)=[1 0 0]; first(i)=size(events,1);
    if ~isempty(cam)
        cam=cam([cam.req]>=0 & abs([cam.age])<=150 & [cam.ready]<=4000);
        [~,order]=sortrows([[cam.ready]' [cam.req]'],[1 2]); cam=cam(order);
        assert(numel(unique(string({cam.id})))==numel(cam));
        for j=1:numel(cam)
            code=find(strcmp(cam(j).label,{'RED','GREEN','OTHER'}));
            events(end+1,:)=[0 j code]; %#ok<AGROW>
        end
    end
    last(i)=size(events,1);
end
% Invalid and duplicated offers, idle samples, a full window, and a reset
% carrying a valid first vote exercise the monitor's event interface.
test=[1 1 1;0 2 1;0 1 1;0 0 2;0 3 9;0 3 1;0 4 1;0 5 1;0 6 1; ...
    0 7 2;0 8 2;0 9 2;0 10 2;0 11 3;1 20 3;0 21 3;0 22 3;0 23 3;0 24 3];
before=size(events,1); events=[events;test];
model='carltron_first_window_monitor'; load_system('simulink');
assert(~bdIsLoaded(model),'Close this monitor before rebuilding it.');
new_system(model); cleanup=onCleanup(@()close_system(model,0));
mw=get_param(model,'ModelWorkspace');
assignin(mw,'replay',[(0:size(events,1)-1)' events]);
assignin(mw,'lastEvent',size(events,1)-1);
set_param(model,'Solver','FixedStepDiscrete','FixedStep','1','StopTime','lastEvent','ReturnWorkspaceOutputs','on');
add_block('simulink/Sources/From Workspace',[model '/Camera events'], ...
    'Position',[45 126 192 174],'VariableName','replay','Interpolate','off','SampleTime','1', ...
    'OutputAfterFinalValue','Holding final value');
block=[model '/First ten votes'];
add_block('simulink/User-Defined Functions/MATLAB Function',block,'Position',[272 103 453 196]);
chart=find(sfroot,'-isa','Stateflow.EMChart','Path',block);
chart.Script=fileread(fullfile(fileparts(mfilename('fullpath')),'signWindowMonitor.m'));
add_block('simulink/Sinks/To Workspace',[model '/Verdict and counts'], ...
    'Position',[530 126 685 174],'VariableName','voting','SaveFormat','Timeseries');
add_line(model,'Camera events/1','First ten votes/1','autorouting','on');
add_line(model,'First ten votes/1','Verdict and counts/1','autorouting','on');
note=Simulink.Annotation(model,'One step per event. Reset on hold entry or exposure change. The output records a diagnostic.');
note.Position=[40 25 700 65];
save_system(model,fullfile(dest,model+".slx"));
simulated=sim(model); out=squeeze(simulated.voting.Data);
if size(out,1)~=size(events,1), out=out'; end
assert(isequal(size(out),[size(events,1) 4]));
assert(isequal(out(limits(:,1),2:4),limits(:,2:4)));
% Compute terminal possibilities from all assignments of the remaining
% slots. This oracle uses neither the monitor logic nor recorded decisions.
for j=1:cases
    n=limits(j,2); r=limits(j,3); g=limits(j,4); possible=false(3,1);
    for rr=0:10-n
        for gg=0:10-n-rr
            verdict=3;
            if r+rr>5, verdict=1; elseif g+gg>5, verdict=2; end
            possible(verdict)=true;
        end
    end
    truth=0; if nnz(possible)==1, truth=find(possible); end
    assert(out(limits(j,1),1)==truth);
end
fc=forecastSignHolds(data);
fc=fc(fc.Model=="Camera completion" & fc.OnsetShiftMs==0,:);
codes=["","RED","GREEN","NO_MAJORITY"];
for j=1:numel(data)
    s=out(first(j):last(j),:);
    v=find(s(:,1)~=0,1);
    if isempty(v)
        assert(fc.Prefix(j)=="");
    else
        assert(codes(1+s(v,1))==fc.Prefix(j) && s(v,2)==fc.PrefixCount(j));
        assert(all(s(v:end,1)==s(v,1)));
    end
end
s=out(before+1:end,:);
assert(isequal(s(:,2)',[1 2 2 2 2 3 4 5 6 7 8 9 10 10 1 2 3 4 5]));
assert(all(s(9:14,1)==1) && s(15,1)==0 && s(end,1)==3);
report=struct('reachableTallyStates',cases,'archiveHolds',numel(data),'interfaceTestSteps',size(test,1), ...
    'simulatedEventSteps',size(events,1),'hardwareOutputs',0,'matlab',version('-release'));
fid=fopen(fullfile(dest,"monitor-verification.json"),"w"); assert(fid>=0); closer=onCleanup(@()fclose(fid));
fprintf(fid,'%s\n',jsonencode(report,PrettyPrint=true)); disp(report)
end
