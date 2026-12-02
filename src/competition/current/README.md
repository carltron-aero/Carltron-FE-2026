# Combined field runtime

The executable sources here come from the Candidate 53 package. The [runtime manifest](runtime-manifest.json) records the source fingerprint and the files changed for this deployment. The same application handles Open and Obstacle. The systemd profile explicitly enables active dual OTOS. The original C53 campaign installed a separate reader on bus 3 for measurement. [Physical campaign and build IDs](../../../docs/testing/combined-field-release.md)

To repeat the eight-layout field campaign, use the original Candidate 53 package and its run settings. The files on this page include the separate active-OTOS deployment changes. [Exact field package and setup](../../../docs/testing/b53/)

## Inspect the startup profile

Install the ROS, camera and Python environments from the [Pi guide](../../../config/pi5/README.md). From the repository root, use the example environment to set the source checkout, Python environment, ROS workspace, recording directory and OTOS bus. The two depth serial paths must resolve to distinct sensors and agree with the left/right calibration. With the Pi environment configured, the following check prints the profile without opening the sensors or enabling drive.

```bash
set -a
source /etc/carltron/robot.env
set +a
bash config/pi5/start.sh combined --check
```

The service calls that check before launching the same profile. It starts after PWM preparation and the LiDAR service. The application has its own readiness gate and accepts a fresh physical press after it becomes ready. The service and launcher were checked offline. Before enabling the service on a rebuilt Pi, confirm the ready cue and button behavior with propulsion disconnected. [Dedicated systemd unit](../../../config/pi5/systemd/carltron-competition@.service)

For a foreground startup after the sensor and motion checks, start the LiDAR driver as described in the Pi guide and run `bash config/pi5/start.sh combined` in the same configured environment. When the application reports ready, press the physical start button. The systemd instance is an alternative owner of the same sensors and outputs. Stop the foreground instance before starting the service.

## Dual OTOS

Each sensor has a reader on its own I²C bus. Two recent agreeing readings contribute to the same rear-axle estimate. The surviving sensor can carry that estimate when the other is stale and the surviving reading qualifies. If the two disagree on translation, the software can retain qualified heading while withholding translation. With both unavailable it stops publishing new samples. The service can use a measured second-sensor calibration. Its mirrored-mount default uses unit calibration scales.

The desktop tests exercise agreement, loss of a source, disagreement, total loss and the button readiness gate. They verify the sample handoff to the motion interface with substituted inputs. [Offline tests](tools/measurement/test_release_start.py) · [Active fuse and fallback logic](src/prod/robot_core/dual_otos.py)
