function summary = matrixRunPhysicalEvidence(out)
% Rebuild results from saved drives with the production robot disconnected.
arguments
    out (1,1) string = string(tempname)
end
root = fullfile(matrixEvidenceRoot(),"models","simulink");
timing = fullfile(root,"localization-timing");
launch = fullfile(root,"parking-launch","launch");
deployment = fullfile(root,"parking-launch","launch-deployment");
signs = fullfile(root,"sign-holds");
previousPath = path;
restorePath = onCleanup(@()path(previousPath));
addpath(timing,fullfile(launch,"src"),deployment,signs);
if ~isfolder(out), mkdir(out); end

timingOut = fullfile(out,"lidar-timing");
timingResult = runRecordedLocalization(timing,timingOut);
archive = fullfile(timing,"results","localization-summary.csv");
options = setvartype(detectImportOptions(archive),["run","camera"],"string");
saved = readtable(archive,options);
assert(isequal(timingResult(:,1:4),saved(:,1:4)),"Optical scoring coverage changed.");
assert(max(abs(timingResult{:,5:end}-saved{:,5:end}),[],"all") < 1e-6, ...
    "Replayed position disagreements differ from the archived result.");
coverage = readtable(fullfile(timingOut,"coverage.csv"));
camera = timingResult(timingResult.camera=="2",:);
assert(all(camera.midpointMedianMm<camera.lateMedianMm), ...
    "One Camera 2 timing alignment did not improve.");
camera = camera(camera.shiftMs==0,:);

launchResult = runParkingLaunchCheck(launch,fullfile(out,"parking-launch.json"));
pairs = launchResult.matchedGeometryPairs;
trials = launchResult.results;
baseline = arrayfun(@(pair)trials([trials.cycle]==pair.baselineCycle).opticalMotionS,pairs);
preload = arrayfun(@(pair)trials([trials.cycle]==pair.preloadCycle).opticalMotionS,pairs);
motor = verifyParkingLaunchDeployment(fullfile(deployment,"applied-launch.json"));

signOut = fullfile(out,"camera-holds");
signResult = runSignHoldReplay(signs,signOut);
runSignWindowMonitor(signs,signOut);
movingTransfer = matrixAuditMovingTransfer(fullfile(out,"moving-transfer"));

summary = struct("steeringTicks",sum(coverage.fastTicks), ...
    "replayedTicks",sum(coverage.matchedTicks), ...
    "lateMedianMmRange",[min(camera.lateMedianMm),max(camera.lateMedianMm)], ...
    "midpointMedianMmRange",[min(camera.midpointMedianMm),max(camera.midpointMedianMm)], ...
    "launchBaselineMs",round(1000*baseline),"launchPreloadMs",round(1000*preload), ...
    "qualifiedFirstWrites",motor.qualifiedCycles,"plannedLaunchCycles",motor.plannedCycles, ...
    "cameraHolds",signResult,"movingTransfer",table2struct(movingTransfer));
writelines(jsonencode(summary,PrettyPrint=true),fullfile(out,"physical-evidence.json"));
fprintf('Reproduced recorded drive results in %s\n',out);
disp(summary);
end
