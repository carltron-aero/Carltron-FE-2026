function summary = runMissionTransfer(folder,destination)
% Score fixed reverse-arc forecasts on later field runs using optical starts.
% The second simulation uses the observed final yaw only for diagnosis.
arguments
    folder (1,1) string = string(fileparts(mfilename('fullpath')))
    destination (1,1) string = folder
end
if ~isfolder(destination), mkdir(destination); end
fixture = jsondecode(fileread(fullfile(folder,'mission-endpoints.json')));
pilot = jsondecode(fileread(fullfile(folder,'arc-geometry-fixture.json')));
g = pilot.geometry;
index = find(abs(g.commandMagnitudes-g.fixedCommand)<1e-10);
assert(isscalar(index) && g.fixedCommand==0.8);
p = pilot.productionGeometry;
neg = matlab.lang.makeValidName('-1');
assert(isfield(p.fixedRadiiM,neg) && isfield(p.endpointBiasM,neg));
r = [g.nominalRadiusM, g.negative.radiiM(index), p.fixedRadiiM.(neg), p.fixedRadiiM.(neg)];
f = [0, g.negative.biasM(1), p.endpointBiasM.(neg)(1), 0];
l = [0, g.negative.biasM(2), p.endpointBiasM.(neg)(2), 0];
model = 'reverse_arc_endpoint_geometry';
load_system(fullfile(folder,model+".slx"));
cleanup = onCleanup(@()close_system(model,0));
rows = {};
runs = items(fixture.runs);
for i = 1:numel(runs)
    run = runs{i};
    if isfield(run,'excluded'), continue; end
    assert(strcmp(run.direction,'COUNTER') && run.steering == -g.fixedCommand);
    windows = items(run.windows);
    for j = 1:numel(windows)
        w = windows{j};
        if isfield(w,'excluded'), continue; end
        b = w.end;
        endXY = [b.xMm; b.yMm];
        targets = [run.targetYawDeg b.yawDeg run.targetYawDeg];
        for k = 1:numel(targets)
            a = w.start;
            source = "optical";
            if k==3
                a = run.controllerStart;
                source = "onboard";
            end
            rot = [cosd(a.yawDeg) -sind(a.yawDeg); sind(a.yawDeg) cosd(a.yawDeg)];
            startXY = [a.xMm; a.yMm];
            turn = deg2rad(mod(targets(k)-a.yawDeg+180,360)-180);
            assert(turn < 0 && turn > -pi);
            arc = struct('turnRad',turn,'radiiM',r,'forwardBiasM',f,'leftBiasM',l);
            s = Simulink.SimulationInput(model);
            s = s.setVariable('arc',arc,'Workspace',model);
            out = sim(s);
            assert(abs(out.arcProgress(end)-1) < 1e-12);
            predicted = startXY + 1000 * rot * [out.forwardForecast(end,:); out.leftForecast(end,:)];
            errors = vecnorm(predicted-endXY,2,1);
            rows(end+1,:) = {string(run.run),w.shiftMs,k==2,source,w.start.frames,b.frames,a.yawDeg,b.yawDeg, ...
                a.xMm,a.yMm,b.xMm,b.yMm,predicted(1,1),predicted(2,1),predicted(1,3),predicted(2,3), ...
                errors(1),errors(2),errors(3),errors(4),norm(endXY-run.targetMm(:))}; %#ok<AGROW>
        end
    end
end
assert(~isempty(rows),'No independently qualified optical endpoints.');
results = cell2table(rows,'VariableNames',{'run','shiftMs','usesObservedFinalYaw','startSource','opticalStartFrames','endFrames', ...
    'startDeg','endDeg','startXmm','startYmm','endXmm','endYmm','symXmm','symYmm','prodXmm','prodYmm', ...
    'symmetricMm','pilotMm','productionMm','radiusOnlyMm','targetMissMm'});
writetable(results,fullfile(destination,'field-forecasts.csv'));
groups = unique(results(:,{'shiftMs','usesObservedFinalYaw','startSource'}),'rows');
for i = 1:height(groups)
    m = results(results.shiftMs==groups.shiftMs(i) & results.usesObservedFinalYaw==groups.usesObservedFinalYaw(i) ...
        & results.startSource==groups.startSource(i),:);
    groups.scored(i) = height(m);
    groups.symmetricMedianMm(i) = median(m.symmetricMm);
    groups.pilotMedianMm(i) = median(m.pilotMm);
    groups.productionMedianMm(i) = median(m.productionMm);
    groups.productionImproves(i) = nnz(m.productionMm < m.symmetricMm);
    groups.maxProductionMm(i) = max(m.productionMm);
    groups.medianTargetMissMm(i) = median(m.targetMissMm);
end
writetable(groups,fullfile(destination,'field-summary.csv'));
summary = groups;
disp(summary)
end

function result = items(value)
if iscell(value)
    result = value;
else
    result = num2cell(value);
end
end
