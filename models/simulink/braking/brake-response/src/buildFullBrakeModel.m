function verification = buildFullBrakeModel(cfg,output,expected,time)
% Provide an editable native preview and check every saved solver tick.
model = 'parking_full_brake_response';
load_system('simulink');
assert(~bdIsLoaded(model));
new_system(model);
cleanup = onCleanup(@()close_system(model,0)); %#ok<NASGU>
assignin(get_param(model,'ModelWorkspace'),'study',cfg);
set_param(model,'Solver','FixedStepDiscrete','FixedStep','study.stepS', ...
    'StopTime','study.stopS','ReturnWorkspaceOutputs','on');
add_block('simulink/Sources/Digital Clock',[model '/Time from brake write'], ...
    'SampleTime','study.stepS','Position',[54 114 150 161]);
add_block('simulink/User-Defined Functions/Level-2 MATLAB S-Function',[model '/Longitudinal response'], ...
    'FunctionName','fullBrakeForecastBlock','Parameters','study','Position',[226 108 392 167]);
add_block('simulink/Sinks/To Workspace',[model '/Forecast speeds'], ...
    'VariableName','forecast','SaveFormat','Timeseries','Position',[492 114 574 161]);
add_line(model,'Time from brake write/1','Longitudinal response/1','autorouting','on');
add_line(model,'Longitudinal response/1','Forecast speeds/1','autorouting','on');
note = Simulink.Annotation(model,'Predictors share the measured initial speed. Output columns are rolling-model extrapolation and the fitted full-brake response.');
note.Position = [52 20 570 62];
save_system(model,fullfile(output,[model '.slx']));
out = sim(model);
assert(max(abs(out.forecast.Time-time))<1e-12);
assert(isequal(size(out.forecast.Data),size(expected)));
error = max(abs(out.forecast.Data-expected),[],'all');
assert(error<1e-12,'Native preview does not match the independently called forecast.');
verification = struct('samples',numel(time),'maximumDifferenceMps',error);
end
