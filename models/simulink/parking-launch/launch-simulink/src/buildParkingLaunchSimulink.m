function model = buildParkingLaunchSimulink(destination, launch)
% Build an editable two-arm launch model using stock Simulink blocks.
model = 'parking_launch_acquisition';
load_system('simulink');
assert(~bdIsLoaded(model),'Close the open launch model before rebuilding.');
new_system(model);
cleanup = onCleanup(@() close_system(model,0));
assignin(get_param(model,'ModelWorkspace'),'launch',launch);
set_param(model,'Solver','FixedStepDiscrete','FixedStep','launch.tickS', ...
    'StopTime','launch.stopS','ReturnWorkspaceOutputs','on');

arm(model,'Baseline acquisition','launch.baseline',[55 113 238 175]);
arm(model,'Preload acquisition','launch.preload',[55 244 238 306]);
add_block('simulink/Sources/Constant',[model '/Frozen motion threshold'], ...
    'Value','launch.motionDuty','Position',[75 373 212 413],'SampleTime','launch.tickS');
add_block('simulink/Sinks/To Workspace',[model '/Baseline log'],'VariableName','baseline', ...
    'SaveFormat','Timeseries','Position',[382 110 499 147]);
add_block('simulink/Sinks/To Workspace',[model '/Preload log'],'VariableName','preload', ...
    'SaveFormat','Timeseries','Position',[382 289 499 327]);
add_block('simulink/Signal Routing/Mux',[model '/Duty comparison'],'Inputs','3', ...
    'Position',[354 163 359 263]);
add_block('simulink/Sinks/Scope',[model '/Acquisition traces'],'Position',[432 196 507 231]);

add_line(model,'Baseline acquisition/1','Baseline log/1','autorouting','on');
add_line(model,'Preload acquisition/1','Preload log/1','autorouting','on');
add_line(model,'Baseline acquisition/1','Duty comparison/1','autorouting','on');
add_line(model,'Preload acquisition/1','Duty comparison/2','autorouting','on');
add_line(model,'Frozen motion threshold/1','Duty comparison/3','autorouting','on');
add_line(model,'Duty comparison/1','Acquisition traces/1','autorouting','on');
caption = Simulink.Annotation(model, ...
    'Requested duty from rest. Both arms share the threshold fitted from earlier robot data.');
caption.Position = [50 27 550 66];
boundary = Simulink.Annotation(model, ...
    'Scope order: baseline, preload, threshold. Each trace holds at the threshold.');
boundary.Position = [382 376 740 414];
save_system(model,fullfile(destination,[model '.slx']));
end

function arm(model,name,prefix,position)
sub = [model '/' name];
add_block('built-in/Subsystem',sub,'Position',position);
% Keep the duty integrator and its feedback path visible in both arms.
constant('Early slew',[prefix '.earlySlew'],[43 36 115 63]);
constant('Later slew',[prefix '.slowSlew'],[43 151 115 178]);
constant('Slew change duty',[prefix '.knee'],[64 221 154 257]);
constant('Logged transition S',[prefix '.regulateAtS'],[254 292 368 327]);
constant('Regulation slew',[prefix '.regulateSlew'],[327 35 419 64]);
constant('Motion threshold','launch.motionDuty',[680 225 785 260]);
add_block('simulink/Logic and Bit Operations/Relational Operator',[sub '/Below slew change'], ...
    'Operator','<','Position',[188 166 232 200]);
add_block('simulink/Signal Routing/Switch',[sub '/Acquisition slew'], ...
    'Criteria','u2 ~= 0','Position',[271 77 312 130]);
add_block('simulink/Sources/Digital Clock',[sub '/Elapsed time'], ...
    'SampleTime','launch.tickS','Position',[268 238 368 269]);
add_block('simulink/Logic and Bit Operations/Relational Operator',[sub '/Logged transition reached'], ...
    'Operator','>=','Position',[413 236 465 280]);
add_block('simulink/Signal Routing/Switch',[sub '/Slew after optional transition'], ...
    'Criteria','u2 ~= 0','Position',[477 77 524 133]);
add_block('simulink/Math Operations/Gain',[sub '/Duty per solver tick'], ...
    'Gain','launch.tickS','Position',[564 89 618 120]);
add_block('simulink/Math Operations/Sum',[sub '/Advance duty'], ...
    'Inputs','++','Position',[670 88 711 121]);
add_block('simulink/Math Operations/MinMax',[sub '/Hold at threshold'], ...
    'Function','min','Inputs','2','Position',[766 82 819 126]);
add_block('simulink/Discrete/Unit Delay',[sub '/Duty state'], ...
    'InitialCondition',[prefix '.initialDuty'],'SampleTime','launch.tickS', ...
    'Position',[867 85 928 125]);
add_block('built-in/Outport',[sub '/Duty'],'Position',[989 97 1021 114]);

wire('Early slew/1','Acquisition slew/1');
wire('Below slew change/1','Acquisition slew/2');
wire('Later slew/1','Acquisition slew/3');
wire('Duty state/1','Below slew change/1');
wire('Slew change duty/1','Below slew change/2');
wire('Elapsed time/1','Logged transition reached/1');
wire('Logged transition S/1','Logged transition reached/2');
wire('Regulation slew/1','Slew after optional transition/1');
wire('Logged transition reached/1','Slew after optional transition/2');
wire('Acquisition slew/1','Slew after optional transition/3');
wire('Slew after optional transition/1','Duty per solver tick/1');
wire('Duty per solver tick/1','Advance duty/1');
wire('Duty state/1','Advance duty/2');
wire('Advance duty/1','Hold at threshold/1');
wire('Motion threshold/1','Hold at threshold/2');
wire('Hold at threshold/1','Duty state/1');
wire('Duty state/1','Duty/1');

    function constant(label,value,coords)
        add_block('simulink/Sources/Constant',[sub '/' label],'Value',value, ...
            'SampleTime','launch.tickS','Position',coords);
    end
    function wire(source,sink)
        add_line(sub,source,sink,'autorouting','on');
    end
end
