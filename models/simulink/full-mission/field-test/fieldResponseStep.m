function state = fieldResponseStep(command,parameters)
% A fitted response to a logged speed request and the existing steering map.
% command = [x, y, heading, speed, yaw rate in deg/s, requested speed,
%            normalized steering, rolling departure].
% parameters = [speed gain, speed time constant, curvature gain, yaw time constant].
%#codegen
dt = .01;
speed = command(4) + (1-exp(-dt/parameters(2)))*(parameters(1)*command(6)-command(4));
% Use Mission Lab's static steering geometry at unit forward speed.
unit = carltronMissionPlant([0;0;0;1;0;1;command(7);command(8)], [3;3;1;dt;.109576;.107861]);
rate = command(5) + (1-exp(-dt/parameters(4)))*(speed*parameters(3)*unit(5)-command(5));
turn = deg2rad(rate)*dt;
heading = command(3) + turn/2;
state = [command(1)+dt*speed*cos(heading); command(2)+dt*speed*sin(heading);
    mod(command(3)+turn+pi,2*pi)-pi; speed; rate];
end
