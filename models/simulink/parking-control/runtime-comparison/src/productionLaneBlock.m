function productionLaneBlock(block)
% Run the pinned production LaneApproachControl at one call per control tick.
block.NumDialogPrms = 2;
cfg = block.DialogPrm(1).Data;
block.NumInputPorts = 2;
block.InputPort(1).Dimensions = 1;
block.InputPort(2).Dimensions = 2;
for k=1:2, block.InputPort(k).DirectFeedthrough=true; end
block.NumOutputPorts = 1;
block.OutputPort(1).Dimensions = 3;
block.SampleTimes = [cfg.stepS 0];
block.RegBlockMethod('Start',@initialize);
block.RegBlockMethod('Outputs',@output);
block.RegBlockMethod('Terminate',@finish);
end

function initialize(block)
cfg = block.DialogPrm(1).Data;
folder = fileparts(mfilename('fullpath'));
path = py.sys.path;
if ~any(strcmp(cellfun(@char,cell(path),'UniformOutput',false),folder))
    path.insert(int32(0),folder);
end
bridge = py.importlib.import_module('lane_runtime_bridge');
runtime = bridge.RuntimeLane(fullfile(folder,'..','data','production'),cfg.initial,block.DialogPrm(2).Data);
set_param(block.BlockHandle,'UserData',struct('runtime',runtime,'tick',-1,'output',zeros(3,1)), ...
    'UserDataPersistent','off');
end

function output(block)
cfg = block.DialogPrm(1).Data;
memory = get_param(block.BlockHandle,'UserData');
tick = round(block.CurrentTime/cfg.stepS);
if memory.tick ~= tick
    assert(tick==memory.tick+1,'Controller solver tick skipped.');
    input = block.InputPort(2).Data;
    result = memory.runtime.step(block.InputPort(1).Data,input(1),cfg.stepS,input(2));
    vector = double(py.array.array('d',result));
    memory.output = vector(:);
    memory.tick = tick;
    set_param(block.BlockHandle,'UserData',memory);
end
block.OutputPort(1).Data = memory.output;
end

function finish(block)
set_param(block.BlockHandle,'UserData',[]);
end
