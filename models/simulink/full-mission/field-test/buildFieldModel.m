function name = buildFieldModel(destination,params,commands)
% Two vehicles, independent state memory, identical command tape. No camera input.
name='carltron_field_vehicle';
assert(~bdIsLoaded(name),'A model with this name is already open.');
load_system('simulink');
new_system(name);
cleanup=onCleanup(@()close_system(name,0));
set_param(name,'Solver','FixedStepDiscrete','FixedStep','.01','StopTime','(size(tape,1)-1)*.01', ...
    'ReturnWorkspaceOutputs','on');
w=get_param(name,'ModelWorkspace');
assignin(w,'tape',commands);
assignin(w,'params',params(:));
add_block('simulink/Sources/From Workspace',[name '/Field commands'], 'VariableName','tape', ...
    'Interpolate','off','SampleTime','.01','OutputAfterFinalValue','Holding final value','Position',[50 124 160 174]);
for k=1:2
    names={'Mission Lab vehicle','Measured response'};
    states={'Baseline state','Response state'};
    outputs={'nominal','response'};
    y=35+(k-1)*210;
    add_block('simulink/Discrete/Unit Delay',[name '/' states{k}], 'InitialCondition','zeros(5,1)', ...
        'SampleTime','.01','Position',[270 y 335 y+38]);
    block=[name '/' names{k}];
    add_block('simulink/User-Defined Functions/MATLAB Function',block,'Position',[275 y+65 490 y+145]);
    chart=find(sfroot,'-isa','Stateflow.EMChart','Path',block);
    f="function next=advance(u,s)";
    g=["%#codegen";"if u(4)>0, s=zeros(5,1); end";"cmd=[s;u(1);u(2);u(3)];"];
    if k==1
        h="next=carltronMissionPlant(cmd,[3;3;1;.01;.109576;.107861]);";
    else
        f="function next=advance(u,s,params)";
        h="next=fieldResponseStep(cmd,params);";
    end
    chart.Script=char(join([f;g;h;"end"],newline));
    add_block('simulink/Sinks/To Workspace',[name '/Log ' outputs{k}],'VariableName',outputs{k}, ...
        'SaveFormat','Timeseries','Position',[568 y+78 674 y+110]);
    add_line(name,'Field commands/1',[names{k} '/1'],'autorouting','on');
    add_line(name,[states{k} '/1'],[names{k} '/2'],'autorouting','on');
    add_line(name,[names{k} '/1'],[states{k} '/1'],'autorouting','on');
    add_line(name,[names{k} '/1'],['Log ' outputs{k} '/1'],'autorouting','on');
    if k==2
        add_block('simulink/Sources/Constant',[name '/Identified parameters'],'Value','params', ...
            'Position',[58 y+148 190 y+185]);
        add_line(name,'Identified parameters/1',[names{k} '/3'],'autorouting','on');
    end
end
save_system(name,fullfile(destination,[name '.slx']));
end
