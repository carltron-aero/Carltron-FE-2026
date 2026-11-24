function runProductionLaneComparison(study,parking)
% Run the pinned controller on recorded requests with alternative brake plants.
if nargin==0
    study=fileparts(fileparts(mfilename('fullpath')));
    parking=fileparts(study);
end
addpath(fullfile(parking,'brake-response','src'));
fixture=jsondecode(fileread(fullfile(parking,'data','approach-fixture.json')));
commands=readtable(fullfile(parking,'data','approach-commands.csv'));
response=jsondecode(fileread(fullfile(parking,'brake-response','results','brake-scores.json')));
selection=response.modelSelection;
index=find(strcmp(selection.methods,selection.selected));
brake=selection.calibrationModels(index);
arms=struct('id',{'baseline','targetRolling','targetDelayed','targetImmediate'}, ...
    'label',{'Baseline','Target model with rolling plant','Target model with brake delay','Target model with immediate brake'}, ...
    'policy',{'baseline','target-model','target-model','target-model'},'brakeVariant',{0,0,1,2});
output=fullfile(study,'results');
if ~isfolder(output), mkdir(output); end
tags={fixture.cases.campaign};
demo=find(strcmp(tags,'parking-precision-383f3d34b38a'));
assert(isscalar(demo));
buildProductionLaneModel(options(demo),study,arms);
name='parking_production_lane_comparison';
load_system(fullfile(study,[name '.slx']));
cleanup=onCleanup(@()close_system(name,0)); %#ok<NASGU>
workspace=get_param(name,'ModelWorkspace');
count=height(commands)*numel(arms);
arm=strings(count,1);
caseId=zeros(count,1); timeS=caseId; capMps=caseId; recordedOtosMps=caseId;
simulatedMps=caseId; simulatedProgressM=caseId; targetMps=caseId; duty=caseId; appliedTargetModel=caseId;
written=0;
for i=1:numel(fixture.cases)
    [cfg,rows]=options(i);
    assignin(workspace,'setup',cfg);
    run=sim(name);
    time=commands.tick(rows)*cfg.stepS;
    cap=checked(run.get('cap'),time,1);
    assert(isequal(cap,commands.targetMps(rows)));
    for k=1:numel(arms)
        states=checked(run.get(sprintf('state%d',k)),time,2);
        control=checked(run.get(sprintf('control%d',k)),time,3);
        assert(states(1,1)==cfg.initial && states(1,2)==0);
        assert(all(states(:,1)>=0) && all(diff(states(:,2))>=0));
        assert(all(control(:,2)>=0 & control(:,2)<=.45));
        current=written+(1:nnz(rows));
        written=written+nnz(rows);
        arm(current)=arms(k).id;
        caseId(current)=fixture.cases(i).id;
        timeS(current)=time;
        capMps(current)=cap;
        recordedOtosMps(current)=commands.recordedOtosMps(rows);
        simulatedMps(current)=states(:,1);
        simulatedProgressM(current)=states(:,2);
        targetMps(current)=control(:,1);
        duty(current)=control(:,2);
        appliedTargetModel(current)=control(:,3);
    end
end
assert(written==count);
writetable(table(caseId,arm,timeS,capMps,recordedOtosMps,simulatedMps,simulatedProgressM, ...
    targetMps,duty,appliedTargetModel),fullfile(output,'production-lane-traces.csv'));
fprintf('Ran %d samples through the frozen production controller in Simulink.\n',count);

    function [cfg,rows]=options(caseIndex)
        entry=fixture.cases(caseIndex);
        rows=commands.caseId==entry.id;
        ticks=commands.tick(rows);
        assert(isequal(ticks,(0:entry.samples-1)'));
        time=ticks*fixture.stepS;
        sourceTime=[0;(ticks(2:end)-.5)*fixture.stepS];
        fits=fixture.leaveOneCampaignOutPlantFits;
        match=strcmp({fits.excludedCampaign},entry.campaign);
        assert(nnz(match)==1);
        cfg=struct('stepS',fixture.stepS,'initial',entry.initialSpeedMps, ...
            'stopTime',time(end),'commandSource',[sourceTime commands.targetMps(rows)], ...
            'rolling',fits(match).coefficients,'brake',brake);
    end
end

function data=checked(signal,time,columns)
assert(max(abs(signal.Time-time))<1e-11);
data=signal.Data;
assert(isequal(size(data),[numel(time),columns]) && all(isfinite(data),'all'));
end
