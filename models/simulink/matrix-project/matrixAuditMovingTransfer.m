function summary = matrixAuditMovingTransfer(output, evidence)
% Reconstruct target crossing and perception provenance from moving field runs.
arguments
    output (1,1) string = ""
    evidence (1,1) string = fullfile(fileparts(fileparts(mfilename("fullpath"))), ...
        "full-mission","field-test","results","moving-transfer")
end
source = jsondecode(fileread(fullfile(evidence,"runs.json")));
pillar = source.pillarXYmm;
for run = reshape(source.runs,1,[])
    measured = readtable(fullfile(evidence,run.optical));
    t = measured.relativeS;
    x = measured.rearXmm;
    y = measured.rearYmm;
    h = measured.headingDeg;
    assert(all(isfinite([t,x,y,h]),"all") && all(diff(t)>0), ...
        "Invalid optical trajectory for %s.",run.run);
    north = h>=60 & h<=120;
    k = find(diff(t)<=source.maximumBracketS & y(1:end-1)<pillar(2) & ...
        y(2:end)>=pillar(2) & north(1:end-1) & north(2:end));
    part = (pillar(2)-y(k))./(y(k+1)-y(k));
    offset = x(k)+part.*(x(k+1)-x(k))-pillar(1);
    alongTime = t(k)+part.*(t(k+1)-t(k));
    close = abs(offset)<=450;
    offset = offset(close);
    alongTime = alongTime(close);
    assert(numel(offset)==numel(run.referenceOffsetsMm) && ...
        all(abs(offset-run.referenceOffsetsMm(:))<.001), ...
        "The optical crossing score changed for %s.",run.run);

    camera = run.camera;
    cameraIds = string({camera.id});
    selected = string({camera.colour});
    qualified = [camera.injected] & [camera.qualified] & [camera.exposureS]<=[camera.availableS];
    available = qualified & [camera.availableS]<=run.commitS;
    expected = string(run.recipe.colour);
    usable = available & selected==expected;
    votes = unique(string(run.voteIDs));
    explained = nnz(ismember(votes,cameraIds(usable)));
    rejectedRed = 0;
    retainedGreen = 0;
    validWindow = ~isempty(votes) && explained==numel(votes);
    if isfield(run,"registeredReader") && run.registeredReader
        bearing = string({camera.bearing});
        registered = string({camera.registered});
        revealed = [camera.revealed];
        earlyRed = qualified & ~revealed & bearing=="RED";
        rejectedRed = nnz(earlyRed & selected=="OTHER");
        usableGreen = qualified & revealed & bearing=="GREEN";
        retainedGreen = nnz(usableGreen & selected=="GREEN");
        linked = ismember(cameraIds,votes);
        validWindow = all(ismember(votes,cameraIds(available))) && explained>0 && ...
            all(selected(qualified)==registered(qualified)) && ...
            ~any(linked & selected~="GREEN" & selected~="OTHER") && ...
            ~any(linked & selected=="GREEN" & ~revealed) && ...
            rejectedRed>0 && rejectedRed==nnz(earlyRed) && ...
            retainedGreen>0 && retainedGreen==nnz(usableGreen);
    end
    supported = validWindow && string(run.committedColour)==expected && ...
        ~contains(run.decisionSource,"fallback",IgnoreCase=true);
    direction = 2*(string(run.recipe.colour)=="RED")-1;
    sidePass = direction*offset>=source.sideThresholdMm;
    commitDistance = NaN;
    before = find(t<=run.commitS,1,"last");
    if ~isempty(before) && before<numel(t) && t(before+1)-t(before)<=source.maximumBracketS
        positionY = interp1(t(before:before+1),y(before:before+1),run.commitS);
        commitDistance = pillar(2)-positionY;
    end
    fullRun = supported && numel(offset)==3 && all(sidePass) && ...
        alongTime(1)-run.commitS>.25 && run.journalComplete && run.parked && run.returnCode==0;
    firstCrossing = NaN;
    if ~isempty(alongTime), firstCrossing = alongTime(1); end
    firstExposure = min([camera(usable).exposureS],[],"omitnan");
    if isempty(firstExposure), firstExposure = NaN; end
    row = table(string(run.run),run.recipe.lidar_onset_m,run.recipe.camera_onset_m, ...
        firstExposure,run.commitS,commitDistance,firstCrossing,explained,numel(offset), ...
        nnz(sidePass),{offset'},run.parked,fullRun,rejectedRed,retainedGreen, ...
        VariableNames=["Run","LiDAROnsetM","CameraOnsetM","FirstUsableExposureS","CommitS", ...
        "AxleBeforeLineAtCommitMm","FirstCrossingS","SupportedVotes","Crossings", ...
        "CorrectSideCrossings","OffsetsMm","Parked","QualifiedMission","RejectedEarlyRed","RetainedGreen"]);
    if exist("summary","var")
        summary = [summary;row]; %#ok<AGROW>
    else
        summary = row;
    end
end
if strlength(output)>0
    if ~isfolder(output), mkdir(output); end
    writelines(jsonencode(table2struct(summary),PrettyPrint=true),fullfile(output,"moving-transfer-audit.json"));
end
disp(summary)
end
