function v = fullBrakeVelocity(time,initial,model)
% Evaluate dv/dt = -(constant + viscous*v) after an effective brake delay.
elapsed = max(0,time-model.delay);
if model.viscous==0
    v = max(0,initial-elapsed*model.constant);
else
    approach = -expm1(-model.viscous*elapsed);
    v = max(0,initial.*(1-approach)-model.constant/model.viscous*approach);
end
end
