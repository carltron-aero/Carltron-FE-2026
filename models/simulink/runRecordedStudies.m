function out = runRecordedStudies(study,out)
% Reproduce a saved-data study without connecting to the robot.
arguments
    study (1,1) string {mustBeMember(study,["localization","mission-timing","parking-launch","sign-holds"])} = "mission-timing"
    out (1,1) string = string(tempname)
end
root = string(fileparts(mfilename("fullpath")));
originalPath = path;
restore = onCleanup(@()path(originalPath));
if ~isfolder(out), mkdir(out); end
switch study
    case "localization"
        folder = fullfile(root,"localization-timing");
        addpath(folder);
        runRecordedLocalization(folder,out);
    case "mission-timing"
        addpath(fullfile(root,"mission-timing"));
        runMissionTiming(out);
    case "parking-launch"
        parking = fullfile(root,"parking-launch");
        launch = fullfile(parking,"launch");
        deploy = fullfile(parking,"launch-deployment");
        transfer = fullfile(parking,"launch-transfer");
        simulink = fullfile(parking,"launch-simulink");
        addpath(fullfile(launch,"src"),deploy,fullfile(transfer,"src"), ...
            fullfile(simulink,"src"),fullfile(parking,"launch-gate","src"), ...
            fullfile(parking,"launch-sensitivity","src"));
        runParkingLaunchCheck(launch,fullfile(out,"launch.json"));
        applied = verifyParkingLaunchDeployment(fullfile(deploy,"applied-launch.json"));
        file = fopen(fullfile(out,"launch-deployment.json"),"w");
        assert(file>=0,"Could not write the deployment result.");
        closeFile = onCleanup(@()fclose(file));
        fprintf(file,"%s\n",jsonencode(applied,PrettyPrint=true));
        clear closeFile
        runParkingLaunchTransfer(transfer,launch,fullfile(out,"launch-transfer.json"));
        runParkingLaunchSensitivity(parking,fullfile(out,"launch-sensitivity.json"));
        runParkingLaunchGate(parking,fullfile(out,"launch-gate.json"));
        runParkingLaunchSimulink(simulink,transfer,fullfile(out,"launch-simulink"));
    case "sign-holds"
        folder = fullfile(root,"sign-holds");
        addpath(folder);
        runSignHoldReplay(folder,out);
        runSignWindowMonitor(folder,out);
end
fprintf('Reproduced %s in %s\n',study,out);
end
