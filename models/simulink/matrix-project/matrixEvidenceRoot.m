function root = matrixEvidenceRoot()
% Resolve the project paths from the source file, independent of working directory.
root = string(fileparts(mfilename("fullpath")));
root = fileparts(fileparts(fileparts(root)));
end
