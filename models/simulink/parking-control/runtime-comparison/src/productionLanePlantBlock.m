function productionLanePlantBlock(block)
% Roll with disjoint campaign parameters. Replace zero-duty response in two arms.
block.NumDialogPrms = 2;
cfg = block.DialogPrm(1).Data;
block.NumInputPorts = 1;
block.InputPort(1).Dimensions = 3;
block.InputPort(1).DirectFeedthrough = false;
block.NumOutputPorts = 1;
block.OutputPort(1).Dimensions = 2;
block.SampleTimes = [cfg.stepS 0];
block.RegBlockMethod('PostPropagationSetup',@allocate);
block.RegBlockMethod('InitializeConditions',@initialize);
block.RegBlockMethod('Outputs',@output);
block.RegBlockMethod('Update',@update);
end

function allocate(block)
block.NumDworks=1;
block.Dwork(1).Name='kinematics';
block.Dwork(1).Dimensions=3;
block.Dwork(1).DatatypeID=0;
block.Dwork(1).Complexity='Real';
block.Dwork(1).UsedAsDiscState=true;
end

function initialize(block)
cfg = block.DialogPrm(1).Data;
block.Dwork(1).Data=[cfg.initial;0;0];
end

function output(block)
memory=block.Dwork(1).Data;
block.OutputPort(1).Data=memory(1:2);
end

function update(block)
cfg=block.DialogPrm(1).Data;
variant=block.DialogPrm(2).Data;
memory=block.Dwork(1).Data;
input=block.InputPort(1).Data;
duty=input(2);
speed=memory(1);
dt=cfg.stepS;
brakeTime=0;
if duty==0 && variant>0
    brakeTime=memory(3)+dt;
    parameters=cfg.brake;
    if variant==2, parameters.delay=0; end
    effective=max(0,brakeTime-parameters.delay)-max(0,memory(3)-parameters.delay);
    parameters.delay=0;
    next=fullBrakeVelocity(effective,speed,parameters);
else
    next=max(0,speed+dt*([1 duty speed]*cfg.rolling(:)));
end
block.Dwork(1).Data=[next;memory(2)+dt*(speed+next)/2;brakeTime];
end
