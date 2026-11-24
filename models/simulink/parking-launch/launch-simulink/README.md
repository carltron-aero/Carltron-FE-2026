# Launch acquisition in Simulink

The [parking field comparison](../launch-transfer/README.md) showed why initial duty alone was insufficient to predict how long the robot would wait to move. The baseline controller slowed its duty ramp above 6% while still seeking motion. The preload variant started above that point and used its own constant ramp.

We built an [editable Simulink model](results/parking_launch_acquisition.slx) with two visible duty states. Each advances on a 0.5 ms solver tick and holds at the 13.5% threshold fitted from earlier OTOS recordings. The default inputs are the first logged requests from the 60 cm lane pair. The baseline uses the two rates from the archived controller, and the preload arm uses its documented 26 percentage points per second. Both arms use the same threshold. The model simulates the command ramp during acquisition. Robot movement is evaluated separately against optical observations.

![Simulink acquisition ramps for the 60 cm lane pair and a replay of the first baseline departure from acquisition](launch-acquisition.png)

Across the eight later starts, the native threshold times reproduced the MATLAB calculation within **1.8 ms** for the policy rates and **0.5 ms** for the original fixed ramp. These differences measure solver discretisation. In the 60 cm pair, the native threshold times were 1.435 s and 0.123 s, while 5 mm of travel appeared at 1.352 s and 0.299 s in Optical Motion Tracking.

## The recorded mode change

The first baseline start switched to regulation after **0.303 s** at **7.4% requested duty**. The logged pose showed about 1.0 mm of forward X change from the first command and a forward speed estimate of 0.0125 m/s. The archived baseline enters regulation when estimated displacement exceeds 0.5 mm and forward speed exceeds 0.010 m/s. The 5 mm optical marker event occurs later and measures a different criterion. [Archived mode and pose samples](data/logged-mode-evidence.json)

For a diagnostic replay we supplied the logged switch time and let the model use the archived post-switch upward slew limit. The native threshold time moved from **1.434 s to 0.530 s**, about **14 ms** after the recorded request crossed that duty. The optical movement criterion was reached at **0.592 s**. The replay uses the observed mode change as an input. The original prediction error remains in the transfer comparison. A predictive model of the transition would also need to represent the controller's motion estimate and its uncertainty.

The [motion gate replay](../launch-gate/README.md) separates the single-sample crossing from sustained estimated motion in the five later baseline starts.

## Run the model

Open [`parking_launch_acquisition.slx`](results/parking_launch_acquisition.slx) in Simulink R2026b and run it. The **Acquisition traces** scope shows baseline, preload and threshold in that order. The initial duty and the two slew rates are in the model workspace variable `launch`. Change `launch.preload.initialDuty` to see how a different starting value changes the threshold time.

To rebuild the model and reproduce the eight comparisons, close the open model and run this command from the model directory.

```matlab
runRecordedStudies("parking-launch")
```

It generates a fresh model, verification JSON and traces in the `launch-simulink` output folder. The [model builder](src/buildParkingLaunchSimulink.m) uses stock Simulink blocks. The [study runner](src/runParkingLaunchSimulink.m) selects the saved cases and checks each threshold time. [Native results](results/native-verification.json) · [Default pair traces](results/pair-2-traces.csv) · [Mode replay traces](results/logged-mode-traces.csv)

The figure renderer requires Python and Matplotlib.

```text
python parking-launch/launch-simulink/src/plot_launch_simulink.py MATLAB_OUTPUT/launch-simulink parking-launch/launch-transfer parking-launch/launch-simulink/launch-acquisition.png
```
