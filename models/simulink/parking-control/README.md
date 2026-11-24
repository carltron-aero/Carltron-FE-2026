# Modeling speed control on the parking approach

On one parking approach the car was still travelling at 0.231 m/s when the controller had requested 0.150 m/s. By the time the brake command went out, the reconstructed brake point was already about 19 mm beyond the lane target. We used the recorded speed requests to ask how much of the overspeed could be reduced by a controller that anticipates the slowdown. The [field diagnosis](../../../docs/testing/parallel-parking.md#a-missed-lane-stop) also identified a separate position error. This model addresses speed tracking on an already aligned lane.

## Comparing the controllers

In each of 22 profiles, all branches start at the recorded speed and receive the same recorded speed cap at 20 ms intervals. Simulink calls a [frozen Python copy of the lane controller](runtime-comparison/data/production/parking_control.py). The target-model branch uses the fitted speed response to estimate the duty needed for the cap and its change, then adjusts it with speed feedback. All branches share a rolling plant fitted without data from the evaluated profile's campaign. [Controller source receipt](runtime-comparison/data/production/source.json) · [Profile inputs](data/approach-fixture.json)

The candidate sometimes requests zero effective duty. In Drive/Brake mode this is a full-brake request, even if it lasts only one control tick. We simulated three responses to it. The first used the rolling fit through zero. The second applied the measured braking model after its fitted 15 ms delay. The third applied the same braking model immediately. The [sustained-brake calibration](../braking/) used stops of at least 120 ms, so it gives only limited evidence about those short pulses.

![Recorded speed cap and four simulated speed and duty profiles in an example where brake timing affects the response](runtime-comparison/results/production-lane-comparison.png)

*Profile 14 illustrates the largest difference between the two applied-brake assumptions among the 20 scored profiles. The shaded region marks the zero-duty tick in the immediate-brake arm.*

| Controller and assumed response at zero duty | Terminal absolute speed error P95 | Zero-duty spells of 20–40 ms |
| --- | ---: | ---: |
| Baseline, rolling response | 0.089 m/s | 0 |
| Target model, rolling response | 0.013 m/s | 15 |
| Target model, fitted brake with 15 ms delay | 0.013 m/s | 15 |
| Target model, immediate brake | 0.021 m/s | 14 |

The terminal score uses the 504 ticks per branch where the recorded cap was at or below 0.18 m/s. Each target-model branch improved terminal P95 on all 20 profiles that reached that interval. The two other profiles remain in the [complete trace](runtime-comparison/results/production-lane-traces.csv). Short braking changed how far the simulated speed fell below the cap. The ranking held across those three assumptions. The model uses prescribed speed caps and has no lateral motion. Final clearance and parking success require a driven comparison. [Per-profile results](runtime-comparison/results/production-lane-summary.json) · [Brake pulse times](runtime-comparison/results/full-brake-spells.csv)

## A recorded short brake pulse

In one separate physical run, the motor outputs were in full brake for 23.9 ms between completed PWM writes. The interpolated OTOS speed was 0.087 m/s at release. The immediate-brake model predicted 0.075 m/s and the delayed model predicted 0.118 m/s. The same ordering held with shifts of −5 and +5 ms in the OTOS time reference. This single pulse anchors the sensitivity comparison in a robot recording. It supplies no distribution of pulse responses. Its starting speed of 0.145 m/s was below the speed band qualified by the held-out sustained stops. [Pulse input and archive hashes](brake-pulse/data/observed-pulse-comparison.json) · [Calculated results](brake-pulse/observed-pulse-results.json)

![The measured 23.9 ms brake pulse with the immediate and delayed model forecasts](brake-pulse/observed-full-brake-pulse.png)

## Reproducing the comparison

The [editable Simulink model](runtime-comparison/parking_production_lane_comparison.slx) opens on the recorded v96 profile. To rebuild and run all profiles, use MATLAB and Simulink R2026b with a MATLAB-compatible Python 3.12 interpreter. Run from the repository root in a fresh MATLAB session. The scratch location preserves the archived traces and their checksums.

```matlab
study = fullfile(pwd, "models", "simulink", "parking-control");
brake = fullfile(pwd, "models", "simulink", "braking", "brake-response");
scratch = string(tempname);
mkdir(scratch);
copyfile(fullfile(study, "data"), fullfile(scratch, "data"));
runtime = fullfile(scratch, "runtime-comparison");
copyfile(fullfile(study, "runtime-comparison"), runtime);
brakeCopy = fullfile(scratch, "brake-response");
mkdir(fullfile(brakeCopy, "results"));
mkdir(fullfile(brakeCopy, "src"));
copyfile(fullfile(brake, "results", "brake-scores.json"), fullfile(brakeCopy, "results"));
copyfile(fullfile(brake, "src", "fullBrakeVelocity.m"), fullfile(brakeCopy, "src"));

pythonExecutable = "path/to/python3.12";
pyenv(Version=pythonExecutable);
addpath(fullfile(runtime, "src"));
runProductionLaneComparison(runtime, scratch);
addpath(fullfile(study, "brake-pulse", "src"), fullfile(brake, "src"));
pulse = runBrakePulseCheck(fullfile(study, "brake-pulse"), brake, ...
    fullfile(scratch, "pulse-recheck.json"));
disp(scratch);
```

From the scratch folder printed by MATLAB, the Python verifier uses only the standard library. It replays the frozen controller on the Simulink state traces and checks target speed, duty and selected policy. The archived comparison verified 9,192 calls.

```bash
python runtime-comparison/src/audit_lane_runtime.py runtime-comparison .
```

The [file manifest](SHA256SUMS.txt) pins this study's inputs, model, source and results. Carltron developed the underlying controller and recorded the robot data. The replay, simulation and report were developed with AI assistance.
