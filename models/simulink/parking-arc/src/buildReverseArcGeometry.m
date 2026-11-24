function model = buildReverseArcGeometry(destination, arc)
% Build the reverse-arc endpoint forecast using only stock Simulink blocks.
arguments
    destination (1,1) string
    arc (1,1) struct
end
[~,name] = fileparts(destination);
model = char(name);
if bdIsLoaded(model)
    close_system(model,0);
end
new_system(model);
set_param(model,'SolverType','Fixed-step','Solver','FixedStepDiscrete', ...
    'FixedStep','0.01','StopTime','1','SaveTime','on','ReturnWorkspaceOutputs','on');
workspace = get_param(model,'ModelWorkspace');
assignin(workspace,'arc',arc);

add_block('simulink/Sources/Digital Clock',part('Arc progress'), ...
    'SampleTime','0.01','Position',[35 110 100 140]);
add_block('simulink/Math Operations/Gain',part('Requested yaw change'), ...
    'Gain','arc.turnRad','Position',[155 109 245 141]);
add_block('simulink/Math Operations/Trigonometric Function',part('Sine of yaw'), ...
    'Operator','sin','Position',[300 60 348 90]);
add_block('simulink/Math Operations/Trigonometric Function',part('Cosine of yaw'), ...
    'Operator','cos','Position',[300 180 348 210]);
add_block('simulink/Math Operations/Bias',part('Cosine minus one'), ...
    'Bias','-1','Position',[379 180 449 210]);
add_block('simulink/Math Operations/Gain',part('Reverse forward displacement'), ...
    'Gain','-sign(arc.turnRad).*arc.radiiM','Position',[496 58 588 92]);
add_block('simulink/Math Operations/Gain',part('Reverse left displacement'), ...
    'Gain','sign(arc.turnRad).*arc.radiiM','Position',[496 178 588 212]);
add_block('simulink/Math Operations/Bias',part('Measured forward endpoint offset'), ...
    'Bias','arc.forwardBiasM','Position',[654 58 750 92]);
add_block('simulink/Math Operations/Bias',part('Measured left endpoint offset'), ...
    'Bias','arc.leftBiasM','Position',[654 178 750 212]);

wire('Arc progress','Requested yaw change');
wire('Requested yaw change','Sine of yaw');
wire('Requested yaw change','Cosine of yaw');
wire('Sine of yaw','Reverse forward displacement');
wire('Cosine of yaw','Cosine minus one');
wire('Cosine minus one','Reverse left displacement');
wire('Reverse forward displacement','Measured forward endpoint offset');
wire('Reverse left displacement','Measured left endpoint offset');

saveSignal('Reverse forward displacement','forwardArc',630,270);
saveSignal('Reverse left displacement','leftArc',630,330);
saveSignal('Measured forward endpoint offset','forwardForecast',823,55);
saveSignal('Measured left endpoint offset','leftForecast',823,175);
saveSignal('Arc progress','arcProgress',170,260);
save_system(model,destination);

    function path = part(block)
        path = [model '/' block];
    end

    function wire(first,second)
        add_line(model,[first '/1'],[second '/1'],'autorouting','on');
    end

    function saveSignal(block,variable,x,y)
        add_block('simulink/Sinks/To Workspace',part(variable),'VariableName',variable, ...
            'SaveFormat','Array','Position',[x y x+108 y+36]);
        wire(block,variable);
    end
end
