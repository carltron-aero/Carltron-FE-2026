function model = buildMissionLab(root, destination, fieldResponse,sensorTelemetry)
% Build one inspectable native feedback loop around the production controller.
if nargin<3, fieldResponse=[]; end
if nargin<4, sensorTelemetry=false; end
model = 'carltron_mission_lab';
if ~isempty(fieldResponse), model='carltron_field_mission'; end
if sensorTelemetry, model='carltron_sensor_mission'; end
load_system('simulink');
assert(~bdIsLoaded(model),'Close the existing Mission Lab model before rebuilding.');
new_system(model);
closeModel = onCleanup(@()close_system(model,0));
ws = get_param(model,'ModelWorkspace');
assignin(ws,'fixtureRoot','.');
assignin(ws,'scenarioJson','{"direction":"COUNTER","slot":"right_60_50","color":"GREEN","speed":0.7,"silence":[0,0]}');
assignin(ws,'vehicleDynamics',[3 3 1 .01 .109576 .107861]);
assignin(ws,'guardDesign',[0 .1968 sqrt(2)*.025 .015 .25 2.1]);
set_param(model,'Solver','FixedStepDiscrete','FixedStep','.01','StopTime','110', ...
    'ReturnWorkspaceOutputs','on');
controller = [model '/Competition controller and motion authority'];
add_block('simulink/User-Defined Functions/Level-2 MATLAB S-Function',controller, ...
    'FunctionName','missionDriverBlock','Parameters','fixtureRoot, scenarioJson','Position',[90 137 330 218]);
guard = [model '/Sighted-sign stopping reserve'];
add_block('simulink/User-Defined Functions/MATLAB Function',guard,'Position',[390 126 560 231]);
chart = find(sfroot,'-isa','Stateflow.EMChart','Path',guard);
chart.Script = fileread(fullfile(root,'carltronCommitmentCap.m'));
add_block('simulink/Sources/Constant',[model '/Reserve assumptions'], ...
    'Value','guardDesign','Position',[252 243 369 273]);
plant = [model '/Rear axle, steering and speed response'];
add_block('simulink/User-Defined Functions/MATLAB Function',plant,'Position',[680 136 875 219]);
chart = find(sfroot,'-isa','Stateflow.EMChart','Path',plant);
chart.Script = fileread(fullfile(root,'carltronMissionPlant.m'));
if ~isempty(fieldResponse)
    set_param(controller,'FunctionName','missionFieldDriverBlock');
    assignin(ws,'fieldParams',fieldResponse(:));
    chart.Script=char(join(["function next=vehicle(u,dynamics,forwardNavigation,fieldParams)"; ...
        "%#codegen";"if forwardNavigation>0";"    next=fieldResponseStep(u,fieldParams);"; ...
        "else";"    next=carltronMissionPlant(u,dynamics);";"end";"end"],newline));
    add_block('simulink/Sources/Constant',[model '/Fitted response'],'Value','fieldParams', ...
        'Position',[545 64 651 94]);
    wire('Competition controller and motion authority/3','Rear axle, steering and speed response/3');
    wire('Fitted response/1','Rear axle, steering and speed response/4');
end
if sensorTelemetry
    set_param(controller,'FunctionName','missionSensorDriverBlock');
    add_block('simulink/Sinks/To Workspace',[model '/Sensor signals at steering'], ...
        'VariableName','sensorTrace','SaveFormat','Timeseries','Position',[400 68 530 101]);
    wire('Competition controller and motion authority/4','Sensor signals at steering/1');
end
add_block('simulink/Sources/Constant',[model '/Vehicle parameters'], ...
    'Value','vehicleDynamics','Position',[580 216 655 247]);
add_block('simulink/Discrete/Unit Delay',[model '/Next 10 ms measurement'], ...
    'SampleTime','.01','InitialCondition','zeros(5,1)','Position',[955 141 1095 183]);
add_block('simulink/Sinks/Stop Simulation',[model '/Mission finished'], ...
    'Position',[185 312 324 351]);
add_block('simulink/Signal Routing/Selector',[model '/Applied speed request'], ...
    'InputPortWidth','8','Indices','6','Position',[580 262 655 300]);
add_block('simulink/Signal Routing/Mux',[model '/Join audit signals'], ...
    'Inputs',num2str(4+double(~isempty(fieldResponse))),'Position',[720 273 735 374]);
add_block('simulink/Sinks/To Workspace',[model '/Measurements and decisions'], ...
    'VariableName','missionTrace','SaveFormat','Timeseries','Position',[821 300 1011 345]);
wire('Competition controller and motion authority/1','Sighted-sign stopping reserve/1');
wire('Reserve assumptions/1','Sighted-sign stopping reserve/2');
wire('Sighted-sign stopping reserve/1','Rear axle, steering and speed response/1');
wire('Sighted-sign stopping reserve/1','Applied speed request/1');
wire('Vehicle parameters/1','Rear axle, steering and speed response/2');
wire('Rear axle, steering and speed response/1','Next 10 ms measurement/1');
wire('Next 10 ms measurement/1','Competition controller and motion authority/1');
wire('Competition controller and motion authority/2','Mission finished/1');
wire('Competition controller and motion authority/1','Join audit signals/1');
wire('Applied speed request/1','Join audit signals/2');
wire('Sighted-sign stopping reserve/2','Join audit signals/3');
wire('Sighted-sign stopping reserve/3','Join audit signals/4');
if ~isempty(fieldResponse)
    wire('Competition controller and motion authority/3','Join audit signals/5');
end
wire('Join audit signals/1','Measurements and decisions/1');
note = Simulink.Annotation(model,'Real competition decisions, an optional speed reserve for an unclassified sign, and the resulting pose fed back every 10 ms.');
if sensorTelemetry
    note = Simulink.Annotation(model,'The controller adapter ray-casts LiDAR and renders fisheye pixels. Sensor telemetry and vehicle state share the 10 ms clock.');
end
note.Position = [90 30 1099 85];
save_system(model,fullfile(destination,model+".slx"));

    function wire(source,target)
        add_line(model,source,target,'autorouting','on');
    end
end
