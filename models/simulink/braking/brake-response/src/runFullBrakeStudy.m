function scores = runFullBrakeStudy(root)
% Fit the archived full-brake response and check it on separate campaigns.
if nargin==0, root=fileparts(fileparts(mfilename('fullpath'))); end
fixture = jsondecode(fileread(fullfile(root,'data','brake-fixture.json')));
assert(strcmp(fixture.format,'carltron-full-brake-response-v1'));
rows = readtable(fullfile(root,'data','measured-brakes.csv'));
observations = fixture.observations;
assert(height(rows)==29*numel(observations));
time = reshape(rows.relativeMs,29,[])/1000;
assert(max(abs(time-(-4:24)'*.005),[],'all')<1e-12);
assert(isequal(reshape(rows.caseId,29,[]),repmat([observations.id],29,1)));
rawTime = time(:,1);
time = rawTime(5:end);
rawVelocity = reshape(rows.otosSpeedMps,29,[]);
velocity = rawVelocity(5:end,:);
assert(all(isfinite(velocity),'all'));
initial = velocity(1,:);
assert(max(abs(initial-[observations.startMps]))<1e-12);
fit = strcmp({observations.split},'calibration');
campaign = string({observations.campaign});
assert(isempty(intersect(campaign(fit),campaign(~fit))));
methods = ["constant","viscous","affine-delayed"];
names = unique(campaign(fit));
errors = zeros(numel(names),numel(methods));
for j=1:numel(names)
    reference = campaign==names(j);
    keep = fit & ~reference;
    for k=1:numel(methods)
        fitted = fitOne(methods(k),time,initial(keep),velocity(:,keep),campaign(keep));
        predicted = fullBrakeVelocity(time,initial(reference),fitted);
        errors(j,k) = mean((predicted-velocity(:,reference)).^2,'all');
    end
end
loss = sqrt(mean(errors,1));
[~,chosen] = min(loss);
models = arrayfun(@(key)fitOne(key,time,initial(fit),velocity(:,fit),campaign(fit)),methods);
rolling = fixture.rollingControllerFit;
extrapolated = struct('constant',-rolling(1),'viscous',-rolling(3),'delay',0);
predicted = {fullBrakeVelocity(time,initial,extrapolated),fullBrakeVelocity(time,initial,models(chosen))};
range = [min(initial(fit)) max(initial(fit))];
transfer = ~fit & initial>=range(1) & initial<=range(2);
extrapolation = ~fit & ~transfer;
assert(nnz(transfer)>0 && nnz(extrapolation)>0);
label = ["rollingExtrapolation","selectedBrakeModel"];
for i=1:2
    scores.Models.(label(i)) = struct( ...
        'withinFitSpeed',evaluate(time,velocity(:,transfer),predicted{i}(:,transfer)), ...
        'outsideFitSpeed',evaluate(time,velocity(:,extrapolation),predicted{i}(:,extrapolation)), ...
        'allHeldOut',evaluate(time,velocity(:,~fit),predicted{i}(:,~fit)));
end
scores.trainingStops = nnz(fit);
scores.heldOutStops = nnz(~fit);
scores.fitSpeedRangeMps = range;
scores.evaluatedWithinFitSpeedMps = [min(initial(transfer)) max(initial(transfer))];
scores.evaluatedOutsideFitSpeedMps = initial(extrapolation);
scores.heldOutCampaigns = unique(campaign(~fit));
scores.modelSelection = struct('methods',methods,'campaignRmsMps',loss, ...
    'selected',methods(chosen),'calibrationModels',models,'rollingExtrapolation',extrapolated);
% Keep the fitted parameters and nominal cohort fixed for this retiming check.
common = time(time<=.115);
shifts = [-.005 0 .005];
for j=1:numel(shifts)
    observed = interp1(rawTime,rawVelocity(:,transfer),common+shifts(j));
    scores.timingSensitivity(j) = struct('shiftMs',1000*shifts(j),'horizonMs',1000*common(end), ...
        'rolling',evaluate(common,observed,fullBrakeVelocity(common,observed(1,:),extrapolated)), ...
        'brake',evaluate(common,observed,fullBrakeVelocity(common,observed(1,:),models(chosen))));
end
candidate = find(transfer);
[~,representative] = min(abs(initial(candidate)-median(initial(candidate))));
selected = candidate(representative);
scores.defaultCase = observations(selected).id;

output = fullfile(root,'results');
if ~isfolder(output), mkdir(output); end
cfg = struct('stepS',time(2),'stopS',time(end),'initialSpeed',initial(selected), ...
    'models',[extrapolated models(chosen)]);
values = [predicted{1}(:,selected) predicted{2}(:,selected)];
scores.nativeComparison = buildFullBrakeModel(cfg,output,values,time);
fid = fopen(fullfile(output,'brake-scores.json'),'w');
assert(fid>=0);
closeFile = onCleanup(@()fclose(fid)); %#ok<NASGU>
fprintf(fid,'%s\n',jsonencode(scores,PrettyPrint=true));
measured = velocity(:);
repeatedTimeS = repmat(time,numel(initial),1);
caseId = repelem([observations.id]',numel(time));
rollingModelMps = predicted{1}(:);
fullBrakeModelMps = predicted{2}(:);
writetable(table(caseId,repeatedTimeS,measured,rollingModelMps,fullBrakeModelMps), ...
    fullfile(output,'brake-predictions.csv'));
fprintf('Fitted %d stops and evaluated %d separate stops. Selected model: %s.\n', ...
    scores.trainingStops,scores.heldOutStops,methods(chosen));
end

function model = fitOne(method,time,initial,measured,campaign)
% Equal weight per campaign so a campaign with more stops cannot dominate.
[~,~,group] = unique(campaign);
count = accumarray(group(:),1);
weight = 1./count(group(:))';
options = optimset('Display','off','TolX',1e-8,'TolFun',1e-12);
switch method
    case "constant"
        delays=0;
        start=2;
    case "viscous"
        delays=0;
        start=16;
    otherwise
        delays=0:.005:.020;
        start=[1 10];
end
minimum=inf;
for delay=delays
    objective = @(param)sum(mean((fullBrakeVelocity(time,initial, ...
        parameters(method,exp(param),delay))-measured).^2,1).*weight);
    [value,cost] = fminsearch(objective,log(start),options);
    if cost<minimum
        minimum=cost;
        model=parameters(method,exp(value),delay);
    end
end
end

function model = parameters(method,value,delay)
coefficients = [0 0];
switch method
    case "constant"
        coefficients(1) = value;
    case "viscous"
        coefficients(2) = value;
    otherwise
        coefficients = value;
end
model = struct('constant',coefficients(1),'viscous',coefficients(2),'delay',delay);
end

function result = evaluate(time,measured,forecast)
speedError = forecast-measured;
distance = 1000*trapz(time,max(0,measured),1);
forecastDistance = 1000*trapz(time,forecast,1);
error = forecastDistance-distance;
result = struct('stops',numel(distance),'speedRmseMps',sqrt(mean(speedError.^2,'all')), ...
    'measuredMedianTravelMm',median(distance),'travelAbsoluteMedianErrorMm',median(abs(error)), ...
    'travelAbsoluteWorstErrorMm',max(abs(error)),'travelWorstUnderpredictionMm',max(max(0,-error)), ...
    'travelMedianSignedErrorMm',median(error));
end
