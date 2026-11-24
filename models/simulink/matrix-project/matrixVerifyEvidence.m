function ledger = matrixVerifyEvidence(destination)
% Check every saved mission without running Python, Simulink or the car.
arguments
    destination (1,1) string = string(tempname)
end
root = fullfile(matrixEvidenceRoot(),"evidence");
catalogue = jsondecode(fileread(fullfile(root,"trace-index.json")));
rows = cell(numel(catalogue),1);
for k=1:numel(catalogue)
    entry = catalogue(k);
    [trace,report,outline] = matrixReadMission(fullfile(root,entry.folder));
    audit = matrixAuditMission(trace,report,string(entry.expected),outline);
    assert(audit.caseId==string(entry.id),"Recorded mission identity differs.");
    audit.group = string(entry.group);
    audit.variant = string(entry.variant);
    audit.archivedScore = entry.accepted;
    rows{k} = audit;
end
ledger = struct2table(vertcat(rows{:}));
if ~isfolder(destination), mkdir(destination); end
writetable(ledger,fullfile(destination,"requirements-ledger.csv"));
assert(all(ledger.overallPass==ledger.archivedScore), ...
    "MATLAB and the archived scorer disagree. Review the exported ledger.");
fprintf('Independently checked %d saved missions. Ledger written to %s\n',height(ledger),destination);
end
