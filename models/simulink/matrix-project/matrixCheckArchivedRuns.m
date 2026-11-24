function results = matrixCheckArchivedRuns
% Project shortcut. Include positive and deliberately corrupted traces.
suite = testsuite(which("matrixEvidenceTests"));
results = run(suite);
assertSuccess(results);
end
