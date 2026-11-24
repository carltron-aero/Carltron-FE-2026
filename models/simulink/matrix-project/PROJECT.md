# Carltron Matrix

A LiDAR return tells our car where a pillar is. A camera image provides the colour it needs to choose a passing side. The two pieces of evidence can arrive at different times. In the Matrix, we inject simulated observations into the live sensor readings as the car drives. We can place a virtual pillar at a known point on the mat, calculate where each sensor would see it and control when it appears in each sensor.

The project follows one case from a simulated course to the moving car. We recreated a late view of a green pillar with a red object in the same part of the image. Simulink lets us compare two policies on that course. The saved drive shows how the revised reader handled the same kind of misleading colour in the live sensor pipeline. The verification shortcuts let you check each result from its own input data.

## Open the project

Extract the complete archive. Open the project file at its root in MATLAB R2026b.

| Shortcut | What it does |
| --- | --- |
| **Start here** | Open this guide. |
| **Inspect the Simulink model** | Open the editable sensor-to-motion feedback model. |
| **Verify archived evidence** | Reconstruct the outcomes from the 20 saved mission traces and six visibility cases, and run the negative controls in MATLAB. |
| **Reconstruct colour failures** | Find early commitments and remove other pillars from the rendered image to identify the smallest scene that reproduces the vote. |
| **Rerun the key experiment** | Run both controllers on the same delayed green-pillar course in Simulink. |
| **Verify recorded robot results** | Replay LiDAR timing and camera voting in Simulink, reconstruct parking launches and verify whether the live planner used injected colour before the car passed the virtual pillar. |

The archived mission evidence checks need MATLAB alone. The recorded robot results also use Simulink. New obstacle-course simulations need Simulink and a Python 3.12 interpreter with NumPy, OpenCV and Pillow. Configure that interpreter in MATLAB before running a new obstacle course. Nothing starts when the project opens. [MATLAB Project commands](https://www.mathworks.com/help/matlab/projects.html) · [MATLAB Python environment](https://www.mathworks.com/help/matlab/ref/pyenv.html)

The [browser replay](../full-mission/field-test/matrix-replay/index.html) is a view of a separate native recolouring experiment. Two cars face the same red pillar. One camera receives green and changes the passing side. Open the local HTML after extraction to compare the trajectories without MATLAB.

## Evidence from the same course

On the clockwise course, the original planner used red from a farther object while the near green pillar was still hidden. It passed the target on the wrong side once per lap, scoring 9 of 12 correct passes. The revised planner looked for colour on the lower face of the LiDAR target and allowed a slow approach where stopping distance permitted it. It waited for green and scored 12 of 12. Both versions parked. The revised policy took five seconds longer, and the minimum clearance elsewhere on the course was smaller. [Experiment and development notes](../full-mission/field-test/SIGHTLINE.md)

The archived Python scorer checks trajectory clearance with the modelled chassis outline. The separate MATLAB audit reconstructs passing side from positions, tests whether a target commitment could have used delivered evidence before passage, checks the command watchdog, and recomputes the parked outline. The tests deliberately corrupt a saved commitment time, a motor request during a watchdog expiry and a parked pose. The audit must reject each corrupted record even when the trace still reports completion.

In the three delayed courses neither change was sufficient by itself. Colour registration alone rejected the unrelated colour and ended at a hold in all three. The slow approach alone got all three cars to park, with none meeting the full acceptance rules. The two changes together completed all three with correct passing sides. [Component comparison](../full-mission/field-test/results/sightline-component-scores.json)

We found early commitments in seven of the 20 saved missions. The search reconstructed three available camera exposures per mission, then removed other pillars from each image until no further removal could preserve the observed vote. In all 21 reconstructed exposures, a single background pillar was sufficient. The projected-face check rejected the unrelated vote in all 21. This is a diagnosis of selected simulated frames. It says which image evidence caused these failures and does not estimate how often the failures occur on the physical course. [Reduced counterexamples](../full-mission/field-test/results/sightline-colour-counterexamples.json)

![The false colour disappears when one background pillar is removed from the same simulated camera view](../full-mission/field-test/results/sightline-counterexample.png)

The [requirements ledger](../full-mission/field-test/results/sightline-requirements-ledger.csv) includes timing and outcome fields for all 20 missions. The traces behind it retain the camera queries, available colour, command authority and vehicle positions. The audit does not feed the true scene back to the controller.

## Reproduce a decision in Simulink

The project keeps the mission model, replay, archived controller and scoring code together. The controller receives a camera image, LiDAR returns and pose estimates. Simulink advances the car, and the new pose changes the next observations. A separate scorer has access to the true modelled layout and trajectory.

The key experiment writes both raw traces, sensor-at-steering records and the native model to a fresh output folder. The full paired comparison also runs the two cases in which a hold is the required outcome.

The six-case visibility sweep keeps the clockwise course and candidate fixed. At both tested delays, the car held before the 240 and 280 mm reveal lines and passed and parked with the 320 mm line. The archive retains the recipes, traces and scores for all six runs. [Outcome grid and clearance](../full-mission/field-test/SIGHTLINE.md#reveal-distance-and-delivery-delay)

~~~matlab
environment = pyenv;
destination = fullfile(tempdir,"carltron-matrix");
matrixRunKeyExperiment(environment.Executable,fullfile(destination,"key"))
runSightlineComparison(environment.Executable,fullfile(destination,"paired"),"all")
matrixRunComponentComparison(environment.Executable,fullfile(destination,"components"))
runSightlineBoundary(environment.Executable,fullfile(destination,"visibility-boundary"))
~~~

The commands run entirely on the desktop. The matched runs assess colour registration and the bounded approach together. We tested colour registration on the moving car with its existing approach policy.

## Check the recorded robot results

The LiDAR timing comparison replays four physical drives with the same wall fits and OTOS history. The beam midpoint reduces the ranges of per-run median position disagreement against Optical Motion Tracking from **20.4–23.3 mm** to **7.5–11.0 mm** at the recorded alignment. The parking comparison reconstructs the time to the first 5 mm of observed travel for two matched pairs, **632 to 161 ms** and **531 to 168 ms**. A separate series of 12 drives supplies the first PWM writes. These recordings support the two decisions tested there. The delayed-green controller comparison uses the simulated vehicle.

~~~matlab
destination = fullfile(tempdir,"carltron-recorded-studies");
matrixRunPhysicalEvidence(destination)
~~~

The runner writes the paired steering estimates, optical comparisons and launch results into the given folder. It also replays 43 recorded sign holds through a Simulink camera-vote monitor and checks the timing against saved planner observations. The saved inputs and methods are included with the project. [LiDAR timing study](../localization-timing/README.md) · [Parking launch study](../parking-launch/launch/README.md) · [Applied PWM check](../parking-launch/launch-deployment/README.md) · [Recorded sign holds](../sign-holds/README.md)

To check just the moving-car result, run `matrixAuditMovingTransfer` in MATLAB. The five saved drives include timestamped camera results and Optical Motion Tracking positions. The audit checks that the planner had received each cited reading before making its decision and recalculates the passing side from the measured positions. In the drive with the revised reader active, it traces 33 rejected red readings and 12 registered green readings to three correct-side passes. It also finds the earlier red run that parked after passing on the wrong side. [Moving-car method and samples](../full-mission/field-test/PILLAR-MATRIX.md#moving-car-with-a-virtual-pillar) · [Onboard decision and crossings](../full-mission/field-test/SIGHTLINE.md#paired-colour-readings-on-the-moving-car)

## Team and AI contributions

Team Carltron developed the competition software, designed the modelling approach and ran the testing campaigns. We used coding agents to help build the Simulink models, develop verification tools and prepare reports.
