function missionSensorDriverBlock(block)
% Expose the sensor-derived pose, scan timing and pixel votes on the model clock.
missionDriverBlock(block,true,true);
end
