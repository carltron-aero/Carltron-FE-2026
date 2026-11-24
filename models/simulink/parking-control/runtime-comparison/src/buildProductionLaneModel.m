function buildProductionLaneModel(cfg, output, arms)
% Compare the production lane logic on both sides of the same feedback loop.
model='parking_production_lane_comparison';
load_system('simulink');
assert(~bdIsLoaded(model));
new_system(model);
cleanup=onCleanup(@()close_system(model,0)); %#ok<NASGU>
assignin(get_param(model,'ModelWorkspace'),'setup',cfg);
set_param(model,'Solver','FixedStepDiscrete','FixedStep','setup.stepS', ...
    'StopTime','setup.stopTime','ReturnWorkspaceOutputs','on');
add_block('simulink/Sources/From Workspace',[model '/Recorded speed cap'], ...
    'VariableName','setup.commandSource','Interpolate','off','SampleTime','setup.stepS', ...
    'OutputAfterFinalValue','Holding final value','Position',[35 231 179 271]);
saveOutput('Recorded speed cap','cap',[157 75 215 104]);
for k=1:numel(arms)
    top=102+117*(k-1);
    name=arms(k).label;
    plant=sprintf('Plant %d',k);
    add_block('simulink/User-Defined Functions/Level-2 MATLAB S-Function',[model '/' name], ...
        'FunctionName','productionLaneBlock','Parameters',sprintf('setup,''%s''',arms(k).policy), ...
        'Position',[249 top 453 top+40]);
    add_block('simulink/User-Defined Functions/Level-2 MATLAB S-Function',[model '/' plant], ...
        'FunctionName','productionLanePlantBlock','Parameters',sprintf('setup,%d',arms(k).brakeVariant), ...
        'Position',[545 top 691 top+40]);
    wire('Recorded speed cap/1',[name '/1']);
    wire([plant '/1'],[name '/2']);
    wire([name '/1'],[plant '/1']);
    saveOutput(name,sprintf('control%d',k),[460 top+49 538 top+77]);
    saveOutput(plant,sprintf('state%d',k),[748 top+5 824 top+34]);
end
annotation=Simulink.Annotation(model, ...
    'The pinned Python lane controller runs inside Simulink. The four branches share the same cap and initial speed.');
annotation.Position=[35 25 797 64];
save_system(model,fullfile(output,[model '.slx']));

    function wire(source,destination)
        add_line(model,source,destination,'autorouting','on');
    end

    function saveOutput(source,name,position)
        add_block('simulink/Sinks/To Workspace',[model '/' name], ...
            'VariableName',name,'SaveFormat','Timeseries','Position',position);
        wire([source '/1'],[name '/1']);
    end
end
