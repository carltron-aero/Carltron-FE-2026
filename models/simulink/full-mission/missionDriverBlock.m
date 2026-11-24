function missionDriverBlock(block,fieldResponse,sensorTelemetry)
% Discrete interface to the frozen controller on memory-only hardware.
if nargin<2, fieldResponse=false; end
if nargin<3, sensorTelemetry=false; end
block.NumDialogPrms = 2;
block.NumInputPorts = 1;
block.NumOutputPorts = 2+double(fieldResponse)+double(sensorTelemetry);
block.InputPort(1).Dimensions = 5;
block.InputPort(1).DirectFeedthrough = true;
block.OutputPort(1).Dimensions = 21;
block.OutputPort(2).Dimensions = 1;
if fieldResponse, block.OutputPort(3).Dimensions=1; end
if sensorTelemetry, block.OutputPort(4).Dimensions=9; end
block.SampleTimes = [0.01 0];
block.SimStateCompliance = 'HasNoSimState';
block.RegBlockMethod('Start', @start);
block.RegBlockMethod('Outputs', @outputs);
block.RegBlockMethod('Terminate', @finish);
end

function start(block)
bridge = py.importlib.import_module('mission_bridge');
root = char(block.DialogPrm(1).Data);
if strcmp(root,'.')
    root = fileparts(which('missionDriverBlock'));
end
mission = bridge.Mission(root, block.DialogPrm(2).Data);
set_param(block.BlockHandle,'UserData',struct('mission',mission, 't',-inf, 'frame',[]), ...
    'UserDataPersistent','off');
end

function outputs(block)
state = get_param(block.BlockHandle,'UserData');
if state.t ~= block.CurrentTime
    state.frame = double(state.mission.next(py.list(num2cell(block.InputPort(1).Data(:)'))));
    state.t = block.CurrentTime;
    set_param(block.BlockHandle,'UserData',state);
end
block.OutputPort(1).Data = state.frame(:);
block.OutputPort(2).Data = state.frame(9);
if block.NumOutputPorts>=3
    block.OutputPort(3).Data=double(logical(state.mission.navigation_response) && state.frame(9)==0);
end
if block.NumOutputPorts==4
    aligned=double(state.mission.sensor_outputs());
    block.OutputPort(4).Data=aligned(:);
end
end

function finish(block)
state = get_param(block.BlockHandle,'UserData');
if isstruct(state) && isfield(state,'mission')
    state.mission.close();
    set_param(block.BlockHandle,'UserData',char(state.mission.summary()));
end
end
