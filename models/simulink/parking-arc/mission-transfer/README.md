# Reverse-turn forecasts on recorded missions

We carried the fixed-steering geometry from the arc trials into twelve recorded counterclockwise missions. Ten reached a parked state. Nine final turns had optical observations at both ends that met the timing and stability checks. Each prediction uses the same onboard starting pose, steering magnitude 0.8 and commanded final heading. The measured endpoint comes from Camera 2. Run bf8cc is the case where the symmetric forecast was closer.

Open MATLAB with Simulink in this directory and run the command below. It reads the two supplied JSON fixtures, loads the editable model and writes new CSVs to a temporary directory. The inputs retain the excluded runs and the alternative camera time alignments.

~~~matlab
summary = runMissionTransfer(pwd, tempname);
disp(summary(summary.shiftMs == 0 & summary.startSource == "onboard" & ~summary.usesObservedFinalYaw, :))
~~~

The primary row contains 9 scored turns. The symmetric median is 17.66 mm and the production median is 7.46 mm to two decimal places. The calibrated forecast is closer in eight turns. The rows using measured final yaw answer a diagnostic question about heading error. That yaw becomes available after the turn. [Per-turn results](field-forecasts.csv) · [Model](reverse_arc_endpoint_geometry.slx) · [Execution and selection](runMissionTransfer.m)
