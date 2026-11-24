function report = runArcGeometryStudy(study, destination)
% Reproduce the archived steering costs, then evaluate the physical endpoints.
arguments
    study (1,1) string
    destination (1,1) string = fullfile(study,'reproduced')
end
if ~isfolder(destination)
    mkdir(destination);
end
source = jsondecode(fileread(fullfile(study,'data','arc-geometry-fixture.json')));
assert(strcmp(source.schema,'carltron-reverse-arc-geometry-v1'));
geometry = source.geometry;
rows = source.observations;
fixedIndex = find(abs(geometry.commandMagnitudes-geometry.fixedCommand)<1e-9,1);
assert(~isempty(fixedIndex),'Missing fixed steering command in candidate table.');
example = find(strcmp({rows.campaign},'v38') & strcmp({rows.trial},'arc-target-03'),1);
assert(~isempty(example));
arc = workspaceParameters(rows(example),geometry);
file = fullfile(destination,'reverse_arc_endpoint_geometry.slx');
model = buildReverseArcGeometry(file,arc);
modelCleanup = onCleanup(@()close_system(model,0));
metrics = cell(numel(rows),1);
exampleTrace = [];
for i = 1:numel(rows)
    row = rows(i);
    arc = workspaceParameters(row,geometry);
    input = Simulink.SimulationInput(model);
    input = input.setVariable('arc',arc,'Workspace',model);
    out = sim(input);
    assert(abs(out.arcProgress(end)-1) < 1e-12);
    forecasts = [out.forwardForecast(end,:)' out.leftForecast(end,:)'];
    uncorrected = [out.forwardArc(end,:)' out.leftArc(end,:)'];
    assert(isequal(size(forecasts),[6 2]));
    costs = vecnorm(forecasts(1:5,:) - row.goalM(:)',2,2);
    costError = max(abs(costs-row.loggedCostsM(:)));
    assert(costError < 1e-9,'Candidate cost mismatch at %s %s.',row.campaign,row.trial);
    [magnitudeError,selected] = min(abs(geometry.commandMagnitudes - abs(row.steering)));
    assert(magnitudeError < 1e-9);
    assert(abs(row.physicalRadiusM-arc.radiiM(selected)) < 1e-9);
    if strcmp(row.policy,'select')
        assert(costs(selected) <= min(costs) + 1e-9,'Selection mismatch at %s %s.',row.campaign,row.trial);
    end
    prediction = forecasts(selected,:);
    endpoint = row.measuredEndpointM(:)';
    predictedEndpointError = norm(prediction-row.loggedForecastM(:)');
    assert(predictedEndpointError < 1e-9,'Logged prediction mismatch at %s %s.',row.campaign,row.trial);
    metrics{i} = struct('campaign',row.campaign,'trial',row.trial,'scenario',row.scenario, ...
        'policy',row.policy,'repeat',row.repeat,'steering',row.steering, ...
        'actualTargetErrorMm',1000*norm(endpoint-row.goalM(:)'), ...
        'symmetricForecastErrorMm',1000*norm(forecasts(end,:)-endpoint), ...
        'radiusOnlyForecastErrorMm',1000*norm(uncorrected(selected,:)-endpoint), ...
        'calibratedForecastErrorMm',1000*norm(prediction-endpoint), ...
        'archiveEndpointDifferenceM',predictedEndpointError,'archiveCostDifferenceM',costError, ...
        'predictedGainMm',1000*(costs(fixedIndex)-costs(selected)), ...
        'nominalEndpointM',forecasts(end,:),'predictedEndpointM',prediction,'allCostsMm',1000*costs');
    if i == example
        exampleTrace = [out.arcProgress(:) out.forwardArc(:,selected) out.leftArc(:,selected) ...
            out.forwardArc(:,6) out.leftArc(:,6)];
    end
end
metrics = [metrics{:}];
paired = comparePairs(metrics,geometry.fixedCommand);
sessions = string({source.campaigns.version});
campaigns = cell(numel(sessions),1);
for i = 1:numel(sessions)
    subset = metrics(strcmp({metrics.campaign},sessions(i)));
    pairs = paired(strcmp({paired.campaign},sessions(i)));
    campaigns{i} = struct('name',sessions(i),'endpoints',numel(subset), ...
        'symmetricMedianMm',median([subset.symmetricForecastErrorMm]), ...
        'radiusOnlyMedianMm',median([subset.radiusOnlyForecastErrorMm]), ...
        'calibratedMedianMm',median([subset.calibratedForecastErrorMm]), ...
        'calibratedMaxMm',max([subset.calibratedForecastErrorMm]),'pairs',numel(pairs), ...
        'pairsImproved',nnz([pairs.observedGainMm]>0));
end
report = struct('method','Normalized progress through a constant-curvature arc. Offsets apply only to the endpoint forecast.', ...
    'endpoints',numel(metrics),'candidateCostsChecked',5*numel(metrics), ...
    'maxArchiveEndpointDifferenceM',max([metrics.archiveEndpointDifferenceM]), ...
    'maxArchiveCostDifferenceM',max([metrics.archiveCostDifferenceM]), ...
    'pairedTrials',numel(paired),'pairsImproved',nnz([paired.observedGainMm]>0), ...
    'medianObservedGainMm',median([paired.observedGainMm]),'medianPredictedGainMm',median([paired.predictedGainMm]), ...
    'interrupted',source.interrupted,'campaigns',[campaigns{:}], ...
    'rows',metrics,'pairs',paired,'exampleTrial',rows(example).trial,'exampleCampaign',rows(example).campaign);
report.interrupted = num2cell(source.interrupted);
writeJson(fullfile(destination,'arc-geometry-results.json'),report);
writetable(array2table(exampleTrace,'VariableNames',{'progress','forwardCalibratedM','leftCalibratedM', ...
    'forwardSymmetricM','leftSymmetricM'}),fullfile(destination,'example-arc.csv'));
fprintf('Checked %d measured endpoints and %d archived steering costs. Selection improved %d of %d pairs.\n', ...
    report.endpoints,report.candidateCostsChecked,report.pairsImproved,report.pairedTrials);
end

function arc = workspaceParameters(row,geometry)
if row.steering < 0
    side = geometry.negative;
else
    side = geometry.positive;
end
arc = struct('turnRad',row.turnRad,'radiiM',[side.radiiM(:)' geometry.nominalRadiusM], ...
    'forwardBiasM',[repmat(side.biasM(1),1,5) 0],'leftBiasM',[repmat(side.biasM(2),1,5) 0]);
end

function pairs = comparePairs(rows,fixedCommand)
eligible = rows(~strcmp({rows.scenario},'midpoint'));
tags = string({eligible.campaign}) + "/" + string({eligible.scenario}) + "/" ...
    + string(sign([eligible.steering])) + "/" + string([eligible.repeat]);
keys = unique(tags,'stable');
pairs = cell(numel(keys),1);
for i = 1:numel(keys)
    pair = eligible(tags == keys(i));
    fixed = pair(strcmp({pair.policy},'fixed'));
    chosen = pair(strcmp({pair.policy},'select'));
    assert(numel(fixed)==1 && numel(chosen)==1 && abs(abs(fixed.steering)-fixedCommand)<1e-9,keys(i));
    pairs{i} = struct('campaign',fixed.campaign,'scenario',fixed.scenario,'repeat',fixed.repeat, ...
        'sign',sign(fixed.steering),'chosenSteering',chosen.steering, ...
        'baselineTrial',fixed.trial,'selectionTrial',chosen.trial, ...
        'fixedErrorMm',fixed.actualTargetErrorMm,'selectedErrorMm',chosen.actualTargetErrorMm, ...
        'observedGainMm',fixed.actualTargetErrorMm-chosen.actualTargetErrorMm, ...
        'predictedGainMm',chosen.predictedGainMm);
end
pairs = [pairs{:}];
end

function writeJson(path,data)
file = fopen(path,'w','n','UTF-8');
assert(file>0,'Could not write %s.',path);
cleanup = onCleanup(@()fclose(file));
fprintf(file,'%s\n',jsonencode(data,PrettyPrint=true));
end
