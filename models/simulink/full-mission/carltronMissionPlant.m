function state = carltronMissionPlant(command, dynamics)
% Advance the rear-axle pose from the command authorized by the motion owner.
% command = [x y yaw speed yawRate target steering rollingExit]
% dynamics = [forward rate, braking rate, wheel response, timestep, R+ and R-]
%#codegen
dt = dynamics(4);
v = command(4);
target = command(6);
rate = dynamics(1);
if abs(target) < abs(v) || sign(target)*sign(v)<0
    rate = dynamics(2);
end
v = v + max(-rate*dt, min(rate*dt, target-v));
steer = command(7);
radius = dynamics(6);
if steer > 0
    radius = dynamics(5);
end
if command(8)>0
    curvature = -tan(steer/.8*atan(.104/radius))/.104;
elseif abs(steer)==.8
    curvature = -sign(steer)/radius;
else
    curvature = -tan(deg2rad(40)*steer)/.104;
end
yawRate = v*curvature*dynamics(3);
dyaw = yawRate*dt;
mid = command(3)+dyaw/2;
yaw = mod(command(3)+dyaw+pi,2*pi)-pi;
state = [command(1)+v*dt*cos(mid); command(2)+v*dt*sin(mid); yaw; v; rad2deg(yawRate)];
end
