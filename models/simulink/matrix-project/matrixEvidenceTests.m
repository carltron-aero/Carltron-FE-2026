function tests = matrixEvidenceTests
tests = functiontests(localfunctions);
end

function testFrozenOutcomes(t)
ledger = matrixVerifyEvidence;
paired = ledger(ledger.group=="frozen",:);
verifyEqual(t,nnz(paired.overallPass & paired.variant=="reference"),1);
verifyEqual(t,nnz(paired.overallPass & paired.variant=="candidate"),6);
verifyEqual(t,height(paired),12);
components = ledger(ledger.group=="component_comparison",:);
verifyEqual(t,height(components),6);
verifyEqual(t,nnz(components.overallPass),0);
end

function testEarlyColourChangesTheVerdict(t)
[trace,report,outline] = fixture("late_cw_candidate");
normal = matrixAuditMission(trace,report,"park",outline);
verifyTrue(t,normal.overallPass);
report.colourCommitments = {{1,report.config.slot,report.config.color}};
changed = matrixAuditMission(trace,report,"park",outline);
verifyFalse(t,changed.observationPass);
verifyTrue(t,changed.missionPass);
verifyEqual(t,changed.firstUnsupportedCommitmentS,1);
end

function testExpiryRejectsAForwardCommand(t)
[trace,report,outline] = fixture("sightline-watchdog");
normal = matrixAuditMission(trace,report,"park",outline);
verifyTrue(t,normal.overallPass);
row = find(trace.expired>0,1);
assert(~isempty(row),"The watchdog fixture must exercise command expiry.");
trace.appliedTargetMps(row) = .05;
changed = matrixAuditMission(trace,report,"park",outline);
verifyFalse(t,changed.commandLeasePass);
verifyEqual(t,changed.firstInvalidCommandS,trace.elapsedS(row));
end

function testParkedFlagRequiresActualBayContainment(t)
[trace,report,outline] = fixture("late_cw_candidate");
trace.xM(end) = .65;
changed = matrixAuditMission(trace,report,"park",outline);
verifyGreaterThan(t,trace.done(end),0);
verifyFalse(t,changed.missionPass);
verifyLessThan(t,changed.bayMarginMm,0);
end

function testMovingColourAuditRejectsAnUnsupportedVote(t)
source = fullfile(matrixEvidenceRoot(),"models","simulink","full-mission", ...
    "field-test","results","moving-transfer");
original = matrixAuditMovingTransfer("",source);
runId = "association-b-eed5f";
corrected = original(original.Run==runId,:);
verifyTrue(t,corrected.QualifiedMission);
verifyEqual(t,[corrected.RejectedEarlyRed,corrected.RetainedGreen, ...
    corrected.SupportedVotes,corrected.CorrectSideCrossings],[33,38,12,3]);

fixture = t.applyFixture(matlab.unittest.fixtures.TemporaryFolderFixture);
manifest = jsondecode(fileread(fullfile(source,"runs.json")));
manifest.runs = manifest.runs(string({manifest.runs.run})==runId);
camera = manifest.runs.camera;
firstRed = find(string({camera.bearing})=="RED" & [camera.injected] & ...
    [camera.qualified] & ~[camera.revealed],1);
manifest.runs.camera(firstRed).colour = 'RED';
copyfile(fullfile(source,manifest.runs.optical),fixture.Folder);
writelines(jsonencode(manifest),fullfile(fixture.Folder,"runs.json"));
corrupted = matrixAuditMovingTransfer("",string(fixture.Folder));
verifyFalse(t,corrupted.QualifiedMission);
verifyEqual(t,corrupted.CorrectSideCrossings,3);
end

function [trace,report,outline] = fixture(id)
[trace,report,outline] = matrixReadMission(fullfile(matrixEvidenceRoot(),"evidence","traces",id));
end
