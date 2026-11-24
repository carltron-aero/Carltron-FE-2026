function audit = matrixVerifySightlineBoundary(destination)
% Cross-check the visibility sweep from saved Simulink traces in MATLAB.
arguments
    destination (1,1) string = string(tempname)
end
root = fullfile(matrixEvidenceRoot(),"models","simulink","full-mission", ...
    "field-test","results","sightline-boundary");
study = jsondecode(fileread(fullfile(root,"boundary-scores.json")));
cases = study.cases;
outcomes = strings(numel(cases),1);
for i = 1:numel(cases)
    row = cases(i);
    [trace,report,outline] = matrixReadMission(fullfile(root,row.id));
    parked = matrixAuditMission(trace,report,"park",outline);
    assert(parked.caseId==string(row.id),"Saved trace and case ID differ.");
    clearance = min(row.metrics.minimum_pillar_gap_mm,row.metrics.minimum_wall_gap_mm);
    outcomes(i) = "failed_acceptance";
    if clearance >= study.simulated_minimum_gap_mm
        if parked.overallPass
            outcomes(i) = "confirmed_pass_and_park";
        else
            held = matrixAuditMission(trace,report,"hold",outline);
            if held.overallPass, outcomes(i) = "hold_without_passing"; end
        end
    end
end
assert(isequal(outcomes,string({cases.outcome})'), ...
    "MATLAB and the archived boundary scorer disagree.");
audit = table(string({cases.id})',[cases.reveal_lead_mm]',[cases.camera_delay_ms]',outcomes, ...
    VariableNames=["caseId","revealLeadMm","cameraDelayMs","outcome"]);
if ~isfolder(destination), mkdir(destination); end
writetable(audit,fullfile(destination,"visibility-boundary-audit.csv"));
fprintf('Checked %d visibility cases. Audit written to %s\n',height(audit),destination);
end
