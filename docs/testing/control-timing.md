# Control timing on the Pi

At 1 m/s the car travels about 13 mm in one period of a 75 Hz control schedule. An occasional long pause can leave a speed or steering command in use for longer than the median rate suggests. The validation-build command adapter checks the age of each request it fetches for DriveBase. During normal forward navigation, a request older than 80 ms can trigger a 0.70 m/s speed ceiling for 0.20 s. Command age and the interval between two calls measure different parts of that path. [Command-age check](../../src/previous-version/src/prod/robot_core/perception.py#L5647)

## Recording load

We compared the detailed drive CSV with a compact recorder in two stationary trials on the Pi. Both used the same source bundle, sensors, other launch arguments and boot, and both recorded native onboard camera images. The application ran its control calculations with actuator commands directed to an in-memory output. We compared equal 7.71 s windows beginning 250 ms after the first allowed command in each trial. The preview in this test is the route calculation that prepares a command. The comparison did not vary browser rendering.

| Start-to-start interval | Detailed CSV median / P95 | Compact recorder median / P95 | Over 20 ms, detailed / compact |
| --- | ---: | ---: | ---: |
| Route preview | 21.78 / 39.31 ms | 15.52 / 34.47 ms | 182 of 327 / 96 of 423 |
| Drive command call | 17.09 / 29.04 ms | 13.74 / 21.14 ms | 144 of 435 / 44 of 550 |

The compact drive interval's median was close to the scheduled 13.33 ms period. Its P95 was 21.14 ms. The command call itself took 5.28 ms at P95 with detailed CSV and 5.06 ms with compact logging. The longer gaps are visible when we measure from the start of one call to the start of the next. The trials ran sequentially with the car stationary, so the result describes the recording workload under those conditions.

![Distributions of route preview and drive command intervals under two logging modes, and time to motor write during a separate parking approach](../figures/control-timing.svg)

*Left and centre, two stationary compute trials with the same schedule. Right, the elapsed time from the control tick to a matching completed motor write in a separate driven test.*

## Floor motion and steering

We compared the original floor-sensor reader thread with a dedicated process using the same software build on the same Pi boot. The car was stationary with drive disabled, live LiDAR and the onboard and field cameras recording. We measured consecutive read completion times in each reader.

| Reader | Run | Sensor cycles | Time between reads, 99th percentile | Read to pose update, 95th percentile |
| --- | --- | ---: | ---: | ---: |
| Original thread | `876f1` | 2,220 | 10.89 ms | 0.26 ms |
| Dedicated process | `76da9` | 2,197 | 7.38 ms | 3.72 ms |

In a subsequent drive with the dedicated reader, `3dac5`, the process produced 150 readings/s and delivered about 138 readings/s to the main process over 36.45 s of navigation. The transport dropped 427 readings. From read completion to receipt, the 95th percentile was 106.53 ms. From read completion to successful steering PWM write it was 117.40 ms across 460 matched updates. We matched the controller and writer records by command sequence and used the timestamp of the floor reading carried by each command. This timing ends at the software write. The run ended before the first lap was complete. [Timing export](data/floor-motion-steering-timing.json)

## Motor writes during a parking approach

On one v96 approach, the controller recorded 157 ticks over 3.15 s. The median interval between ticks was 18.68 ms and the 95th percentile was 27.61 ms. We matched 152 motor writes to the tick that requested their duty value. From tick start to the completed write, the median was **1.99 ms**, P95 was **5.12 ms** and the maximum was **8.47 ms**. The calculation counts completed writes within that window.

The motor PWM carrier was 20 kHz, with a period of 0.05 ms. The timing at right measures a software write to Linux sysfs. Wheel response, duty application at a carrier edge and end-to-end sensor age need their own measurements. This is the approach that later stopped beyond its lane target. Its timing trace helps separate missed speed or position targets from the time spent delivering the motor command in that trial. [Lane-stop reconstruction](parallel-parking.md#a-missed-lane-stop) · [Timing export and calculation](REPRODUCING.md#checking-control-timing)
