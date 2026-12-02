function summary = runAwardChecks(pythonExecutable,destination)
% Regenerate the paired mission and visibility tests, then audit the field crossings.
arguments
    pythonExecutable (1,1) string
    destination (1,1) string
end
assert(~isfolder(destination) && ~isfile(destination),"Choose an unused output path.");
root = string(fileparts(mfilename('fullpath')));
oldPath = path;
restore = onCleanup(@() path(oldPath));
addpath(fullfile(root,"full-mission","field-test"),fullfile(root,"matrix-project"));
summary.paired = runSightlineComparison(pythonExecutable,fullfile(destination,"paired"));
summary.boundary = runSightlineBoundary(pythonExecutable,fullfile(destination,"visibility-boundary"));
summary.moving = matrixAuditMovingTransfer(fullfile(destination,"moving-transfer"));
pairs = struct2cell(summary.paired.pairs);
reference = nnz(cellfun(@(item) item.reference.accepted,pairs));
combined = nnz(cellfun(@(item) item.candidate.accepted,pairs));
assert(numel(pairs)==6 && reference==1 && combined==6,"Paired-case acceptance changed.");
outcomes = string({summary.boundary.cases.outcome});
assert(nnz(outcomes=="hold_without_passing")==4 && nnz(outcomes=="confirmed_pass_and_park")==2, ...
    "Visibility boundary outcomes changed.");
moving = summary.moving;
active = strcmp(moving.Run,"association-b-eed5f");
assert(nnz(active)==1 && moving.SupportedVotes(active)==12 && moving.CorrectSideCrossings(active)==3 && ...
    moving.RejectedEarlyRed(active)==33 && moving.RetainedGreen(active)==38 && moving.QualifiedMission(active), ...
    "The recorded moving-car result changed.");
writelines(jsonencode(struct('reference_passes',reference,'combined_passes',combined, ...
    'held_cases',4,'parked_boundary_cases',2,'moving_correct_crossings',moving.CorrectSideCrossings(active)), ...
    PrettyPrint=true),fullfile(destination,"checks.json"));
end
