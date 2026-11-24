# Simulated missions with measured LiDAR timing

A recorded replay can show when the controller made a decision on the original trajectory. We also wanted to see what changes when a LiDAR result arrives late on a newly simulated approach. The Simulink model generates fresh ranges from the changing position of the car. We used the recorded timings to control when those results become available to the simulation's wall fit and obstacle detector. The archived planner and command authorisation act on the resulting observations.

## Acquisition and delivery schedule

In the two loaded drives, `a0f5a` and `38e16`, we matched each physical sweep to the worker application record with the same beam midpoint. A match uses `lidar_apply_enter_t`, the time the result entered the application function. The diagnostic row's own timestamp can occur considerably later. Across the full source recordings, 685 of 890 sweeps matched in the encoder-on run and 688 of 755 matched in the encoder-off run. Scans without a matched application produce no simulated result. The simulator evaluates capture and delivery at the first 10 ms tick at or after each epoch. If a mission outlasts a source trace, it continues with that trace's median scan interval and application delay. [Physical timing study](../../mission-timing/) · [Timing export](makeTimingCases.py) · [Matched inputs and source hashes](results/pi-consumer-timing-cases.json)

We held the field, steering, vehicle response, colour classifier and noise settings fixed for the three Simulink runs. One branch used a fixed 70 ms scan interval and 50 ms delay. The other two used the schedules above. We measured the age of the last accepted **simulated** wall fit at each eligible tick.

| LiDAR schedule | Wall-fit age P95 | Ticks at least 200 / 300 ms old | Correct crossings | Parked |
| --- | ---: | ---: | ---: | --- |
| Fixed interval and delay | 110 ms | 0 / 0 | 12/12 | Yes |
| Encoder-on field schedule | 510 ms | 1,568 / 648 | 12/12 | Yes |
| Encoder-off field schedule | 193 ms | 208 / 0 | 12/12 | Yes |

The encoder-off simulation used 14 scans from the median continuation. The encoder-on run ended within its recording. The results show that a fixed delay can conceal long periods of old wall support. The worker application timestamp is upstream of the controller's accepted-map observation. The camera, OTOS and Linux scheduling paths have their own timing. This model uses a simplified estimator and the 200/300 ms columns are diagnostics. On the physical car those thresholds request coasting and braking. A successful run here therefore cannot establish that the deployed estimator or motion owner would complete the same route under that schedule. [Scores and timing coverage](results/pi-consumer-timing-scores.json) · [Native trajectories, sensor signals and model](results/pi-consumer-timing-native.zip)

## Layout draw

The scenario generator selects the single-sign section and colour, removes the corresponding card, draws three cards without replacement and places them clockwise. It independently samples the bay and direction. Signs on the parking straight move to the row nearest the island. The whole field is then rotated into the same bay-at-bottom reference used by the car. The generator records the seed, card numbers and original bay section. The simulated car starts in the bay. This study covers the standard obstacle draw, with the standard traffic signs. [WRO field rules and card deck, pages 13–16](https://wro-association.org/wp-content/uploads/WRO-2026-Future-Engineers-Self-Driving-Cars-General-Rules.pdf) · [Parking-straight clarification](https://wro-association.org/competition/questions-answers/) · [Generator](makeRuleCases.py) · [Saved layouts](results/rule-draw-cases.json)

Nine of the 12 draws passed the geometric checks and parked. Across all 12 draws, including the unfinished laps, the car made **163 of 210** required crossings on the correct side. On `26112405` the controller committed green for the pillar ahead of the bay at **3.65 s**. The chassis contacted the same pillar at **7.39 s** while still leaving the bay. The rerun produced the same trajectory. On `26112406` and `26112409` the car remained stopped at the 110 s simulation limit, with close-colour recovery suppressed by the motion checks. Together these cases exercise two different decisions, choosing a departure path with adequate clearance and finding a feasible recovery after a stop. [Per-course scores](results/rule-draw-scores.json) · [Native trajectories and sensor signals](results/rule-draw-native-results.zip)

The original single-pillar fixture counted crossings along one northbound straight. The four-straight scorer checks the geometry on any section. We verified that removing the fixed-straight assertion from the rule-draw harness left the successful `26112400` trajectory and the departure-contact trajectory byte-identical. A separate OpenCV exception interrupted `26112402` during the first batch. Its rerun completed and is the one scored. The native archive retains the case configuration and the test-harness verdict alongside the independently scored motion.

## Run the saved timing comparison

Use MATLAB and Simulink R2026b with the in-process Python environment from the [reproduction guide](../../REPRODUCE.md). Put the `full-mission` folder on Python's import path before starting MATLAB. From that folder, run:

```matlab
environment = pyenv;
study = fullfile(pwd,"field-test","results");
parameters = readmatrix(fullfile(study,"parameters.csv"));
output = string(tempname);
runMissionLab(environment.Executable,output, ...
    fullfile(study,"pi-consumer-timing-cases.json"),parameters,true);
```

Use `rule-draw-cases.json` as the case file to run the saved WRO layouts. `scoreCourses.py` checks the sides of the crossings, body clearance and the stopped outline directly from the Simulink trajectories.
