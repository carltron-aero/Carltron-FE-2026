# Using the parking preload on the robot

The [paired optical launches](../launch/README.md) showed that an initial duty below the fitted breakaway threshold lets the robot move sooner. In a later clockwise parking campaign, we checked that the configured preload reached the motor on the normal approach. That campaign used the parking measurement program on the physical robot and included all four approach lanes.

| Lane | Scheduled approaches | First PWM update agreed with the request |
| --- | ---: | ---: |
| 40 cm | 1 | 1 |
| 50 cm | 2 | 2 |
| 60 cm | 2 | 2 |
| 80 cm | 7 | 7 |

The controller began each approach at 10.0% and the first ramp step requested **10.52%**. Completed writes to the two motor PWM channels reconstructed the same **10.52% applied duty on all 12 approaches**, within the PWM register resolution. The write completed **1.6–4.7 ms** after the controller tick in this recording. That interval measures command delivery. Time to physical motion was measured in the earlier Optical Motion Tracking comparisons.

The campaign completed all 12 scheduled cycles. It also varied staging and handoff settings, so it shows how the preload was used across the lanes. The earlier matched pairs provide the comparison with the previous launch policy. This was the v90 parking measurement build. The [production lane comparison](../../parking-control/README.md) covers a separate model-based rolling policy.

## Verify the applied duty in MATLAB

From the model directory, run `runRecordedStudies("parking-launch")`. The check starts from the last logged duty and period on each motor channel before the first approach tick. It requires both channels to begin at full brake. It then applies every completed motor write up to the second tick and reconstructs the first forward Drive/Brake duty. The result includes each scheduled cycle and the measured interval from its first request to the completing write.

The [input extract](applied-launch.json) identifies the run, controller sources and original log hashes. The [MATLAB output](matlab-result.json) retains the per-cycle values. The [archive extraction source](export_launch_deployment.py) checks the controller archive against the hashes in the run receipt before extracting the PWM and command records. Raw camera and native recordings were retained separately. The supplied extract is sufficient to rerun the MATLAB check.
