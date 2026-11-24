function fullBrakeForecastBlock(block)
% Simulink evaluates both longitudinal forecasts after the same brake write.
block.NumDialogPrms = 1;
configuration = block.DialogPrm(1).Data;
block.NumInputPorts = 1;
block.InputPort(1).Dimensions = 1;
block.InputPort(1).DirectFeedthrough = true;
block.NumOutputPorts = 1;
block.OutputPort(1).Dimensions = numel(configuration.models);
block.SampleTimes = [configuration.stepS 0];
block.RegBlockMethod('Outputs',@publish);
end

function publish(block)
config = block.DialogPrm(1).Data;
t = block.InputPort(1).Data;
values = arrayfun(@(model)fullBrakeVelocity(t,config.initialSpeed,model),config.models);
block.OutputPort(1).Data = values(:);
end
