# Moving off on the parking approach

The motor needs more effort to move the robot from rest than to keep it rolling. The parking controller limits how quickly duty can rise. With a low initial duty, the robot can spend much of the approach time waiting for enough effort to move. We tested starting that same ramp at about 10.3% effective duty while retaining the requirement to confirm motion before increasing the requested speed.

In two comparisons using the same lane and staging geometry, the preset reduced the time to 5 mm of motion observed by Optical Motion Tracking from **632 to 161 ms** and from **531 to 168 ms**. The first pair ran without the preset and then with it. The final pair ran in the opposite order. The two other approaches used the preset and shifted the later staging target by 5 mm. All six recorded cycles completed and finished contained. In the two same-geometry pairs, the settled lane-stop error changed by −1.08 and +0.39 mm, and settled bay-mouth clearance changed by +0.54 and −2.58 mm. The clearest measured change was earlier motion. The battery state was unrecorded.

![Applied forward duty in the first pair, with optical launch times and model predictions for the four preload runs](parking-launch.png)

[Explore both measured pairs](replay.html) by selecting the pair and scrubbing the applied duty and optical travel.

The [sensitivity analysis](../launch-sensitivity/README.md) repeats the comparisons with other motion thresholds and frame timing assumptions.

## A model of the time to move

We used MATLAB to identify a duty threshold of **13.5%** and an early ramp of **26.8 percentage points/s** from the two runs without the preset. For each run, the ramp estimate uses completed motor-bridge writes in the first 80 ms. The threshold uses the applied duty at the first qualified movement in native OTOS. The model predicts when the early duty ramp will reach that threshold. On the four preset runs, it receives only the first applied duty and its write time. No later duty or motion from those runs enters the prediction.

Against the separately recorded 5 mm optical criterion, median absolute prediction error was **54 ms**, compared with **358 ms** for a fixed delay learned from the same two calibration runs. Querying the archived optical times 35 ms earlier or later left the threshold model closer. Its nominal predictions all came before the optical threshold. The criteria use different distances and sampling times. This is a retrospective, within-campaign check of how the preset affects launch time.

The launch test changes how quickly the robot begins moving. The production lane-controller study asks how well it tracks a falling speed request and stops. A later lab build used the preset on the normal approach and kept the previous policy for partial-arc resumes. That configuration was checked with the robot stationary. [Stationary configuration receipt](data/later-configuration.json) · [PWM verification in a later driven campaign](../launch-deployment/README.md) · [Lane-controller comparison](../../parking-control/README.md)

The next campaign changed the baseline ramp. We carried the fitted threshold into eight recorded starts and checked what the new controller rates explained. [Later field trials](../launch-transfer/README.md)

## Reproduction

From the model directory, run `runRecordedStudies("parking-launch")` in MATLAB R2026b. It extracts the time to motion from the packaged native and optical measurements, fits the model, and writes `launch.json` to the returned output directory. Its OTOS criterion requires 3 mm of forward progress and four consecutive velocity samples above 0.022 m/s. Optical motion is measured from the stationary median against the documented lane direction, using Camera 2's archived timing. The fixture also preserves the six completed lane endpoints and final clearances from the campaign receipt.

[Measurement fixture and source hashes](data/launch-fixture.json) · [MATLAB results](launch-results.json) · [MATLAB model](src/runParkingLaunchCheck.m) · [Archive extraction](src/export_parking_launch.py)

Use Python with Matplotlib to regenerate the figure from the supplied study output.

```text
python parking/launch/src/plot_parking_launch.py parking/launch parking/launch/parking-launch.png
```

Regenerate the replay data from the same measurement fixture and MATLAB outputs.

```text
python parking/launch/src/export_launch_replay.py parking/launch parking/launch/launch-evidence.js
```
