# Launch model on later parking trials

The [first launch study](../launch/README.md) fitted a simple duty ramp on one campaign. Later parking trials used a different baseline controller. Below 6% requested duty it raises the request at 30 percentage points per second. If it is still acquiring motion above 6%, it slows to 6 percentage points per second. The preload policy starts near 10.3% and has its own 26-point ramp. We checked this logic against the source files identified by the run receipts.

We recovered Camera 2 frames for all eight recorded starts. The same frozen camera mapping was used throughout. In each of the first three scheduled pairs, the preload reached 5 mm of forward optical displacement earlier.

| Scheduled pair | Lane | Baseline | With preload | Earlier with preload |
| --- | ---: | ---: | ---: | ---: |
| 1 | 50 cm | 0.592 s | 0.189 s | 0.403 s |
| 2 | 60 cm | 1.352 s | 0.299 s | 1.053 s |
| 3 | 50 cm | 1.475 s | 0.186 s | 1.288 s |

Six of the twelve scheduled slots started. Two baseline slots were reattempted, giving eight launches and five completed parking-and-return cycles. One intervening session stopped during initialisation. The table uses each slot's first start. The fixture retains the repeated starts, the session that never reached an approach and the six unstarted slots. A fast launch and a completed cycle are separate outcomes.

![The requested duty in one pair and the optical and predicted times for all eight starts](transfer.png)

## Predicting the later starts

We kept the original 13.5% threshold learned on v59. Both predictions start with the first logged duty request on each later approach. One retains v59's ramp. The other uses the rates from the exact controller package for each later variant. Neither uses subsequent movement or commands to predict when the threshold will be reached.

| Evaluation at nominal camera alignment | Frozen v59 ramp median absolute error | Later policy rates median absolute error |
| --- | ---: | ---: |
| First attempt in each of six slots | 141 ms | 75 ms |
| All eight starts with repeats | 521 ms | 75 ms |

The model with the later policy rates was closer on seven of eight starts. A ±35 ms optical timing check preserved the direction of the first-attempt comparison. The first baseline start was the main exception. It switched to regulation at 0.303 s, when requested duty was about 7.4%, before the 5 mm optical event at 0.592 s. A model that stays in acquisition until 13.5% predicted 1.436 s there. That failure shows why the controller's motion gate matters as well as the duty threshold. The later data provide the requested PWM, while the older calibration used completed PWM writes. The optical clock still carries the provisional exposure correction.

The comparison supports carrying the preload forward for normal approaches and logging the actual transition out of acquisition when comparing batteries or recovery paths. It measures the start transient. The different stopping policy and the later pullout faults need their own tests.

The [editable Simulink version](../launch-simulink/README.md) checks the threshold calculations and replays the earliest baseline switch using its recorded time. In that diagnostic the modeled duty threshold occurred at 0.530 s, compared with the recorded requested-duty crossing at 0.516 s. The optical time stayed at 0.592 s. The [motion gate replay](../launch-gate/README.md) reconstructs the first qualifying tick from the saved onboard estimates without supplying the observed switch time as an input.

## Reproduction

From the model directory, run `runRecordedStudies("parking-launch")` in MATLAB R2026b. It uses the [frozen fit from v59](../launch/launch-results.json), the [later measurements](data/transfer-fixture.json) and the rates checked against the recorded controller versions. It writes `launch-transfer.json` to the returned output directory. The fit is independent of the later block. The rates were checked in this retrospective analysis of the logged policy.

Each camera frame used in the extract was checked against the frame journal before decoding. Fixed markers were checked around the launch windows. The optical time to motion uses two consecutive detections at least 5 mm ahead of the stationary median, with at most 100 ms between detections. The fixture retains video-journal, calibration, command-log and controller source hashes. [Extracted inputs](data/transfer-fixture.json) · [Full MATLAB scores](transfer-results.json) · [MATLAB model](src/runParkingLaunchTransfer.m) · [Archive extractor](src/export_parking_launch_transfer.py)

Regenerate the figure with Python and Matplotlib.

```text
python parking/launch-transfer/src/plot_launch_transfer.py parking/launch-transfer parking/launch-transfer/transfer-reproduced.json parking/launch-transfer/transfer.png
```
