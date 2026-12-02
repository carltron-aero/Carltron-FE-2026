# Raspberry Pi 5 platform files

These files prepare a Raspberry Pi 5 for the onboard application on 64-bit Ubuntu 24.04, Python 3.12 and ROS 2 Jazzy. The same device setup supports the original-motor application and the packaged field build. The foreground launcher selects which source tree runs.

## From an empty SD card

1. Flash 64-bit Ubuntu Server 24.04 for Raspberry Pi with [Raspberry Pi Imager](https://ubuntu.com/download/raspberry-pi). Boot with the drive motor and steering servo disconnected. Install ROS 2 Jazzy from the [ROS package instructions](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html), then install the system packages below.
2. Set the boot options and PWM permissions below. Prepare the [S3 driver](#lidar-driver) and the [pinned camera build](#camera-libraries). Give the Pi account access to the applicable UART, I²C, video and GPIO devices. The recorded account belongs to `dialout`, `i2c`, `video` and `pwm`. Verify the PWM and GPIO device names on this kernel.
3. Create the Python environment from the repository root. The lock file contains the recorded virtual-environment versions of gpiod, OTOS and both I²C dependencies. Use the Ubuntu copies of NumPy, OpenCV and GPIO Zero with the Python bindings built for the installed ROS and camera libraries.

```bash
sudo apt install device-tree-compiler gpiod i2c-tools git build-essential util-linux \
    python3-venv python3-numpy python3-opencv python3-gpiozero python3-serial \
    python3-colcon-common-extensions ros-jazzy-ros-base ros-jazzy-sensor-msgs
python3 -m venv --system-site-packages .venv
.venv/bin/python -m pip install --require-hashes --only-binary=:all: \
    -r config/pi5/requirements-cp312-arm64.txt
```

Continue with the [live-field profile and bench checks](../../docs/setup.md#checking-the-sensors-before-driving). The recorded platform and wheel versions give a baseline for the replacement Pi. Use the on-car checks to confirm the new kernel's device assignments and sensor delivery.

## Depth devices for the recorded Obstacle packages

Candidate 53 and Candidate 55 open the two SEN0581 sensors by their recorded Linux serial paths. For replacement sensors, keep the application archive intact and create aliases for the new devices. With the drive motor and steering servo disconnected, plug in each sensor separately and run `ls -l /dev/serial/by-id/` to identify its path. Left and right are relative to the car's forward direction.

```bash
recorded_left=/dev/serial/by-id/usb-SIPEED_SIPEED_Meta_Sense_Lite_202206_D1D912-if00-port0
recorded_right=/dev/serial/by-id/usb-SIPEED_SIPEED_Meta_Sense_Lite_202206_29F412-if00-port0
actual_left=/dev/serial/by-id/REPLACE_WITH_LEFT_ID
actual_right=/dev/serial/by-id/REPLACE_WITH_RIGHT_ID

test -c "$actual_left" && test -c "$actual_right" && ! test "$actual_left" -ef "$actual_right" &&
    { test "$actual_left" -ef "$recorded_left" || sudo ln -sT "$actual_left" "$recorded_left"; } &&
    { test "$actual_right" -ef "$recorded_right" || sudo ln -sT "$actual_right" "$recorded_right"; } &&
    ls -l "$recorded_left" "$recorded_right"
```

An existing alias to a different device causes the command to fail. Check the physical left and right connections before correcting that mapping. These aliases live under `/dev` and must be recreated after a reboot. Confirm `python -c 'import serial'` inside the robot environment, then use the motor-disconnected `--stationary` check from the [field start procedure](../../docs/testing/b53/#repeat-a-field-start).

## Boot configuration and PWM

The [overlay source](pwm-pi5-overlay.dts) binds GPIO12, GPIO13, GPIO18 and GPIO19 to RP1 PWM0. The [compiled overlay](pwm-pi5.dtbo) comes from the prepared Pi's software archive. Its SHA-256 is `b6c8d6c493cb6143c7d07158c08b90f6041e9e97700fd6fed0c57a3d70181f06`.

On a separate Pi 5 installation, compile and install the overlay with the device tree compiler.

```bash
dtc -@ -I dts -O dtb -o /tmp/carltron-pwm-pi5.dtbo config/pi5/pwm-pi5-overlay.dts
sudo install -m 0644 /tmp/carltron-pwm-pi5.dtbo /boot/firmware/overlays/pwm-pi5.dtbo
```

These are the application-specific entries from the prepared system's boot configuration. Add them to the Pi 5 section of `/boot/firmware/config.txt` alongside the distribution's boot settings, then reboot the separate Pi with the motor and servo disconnected.

```ini
dtparam=i2c_arm=on
dtparam=i2c_arm_baudrate=400000
dtoverlay=imx219,cam0
enable_uart=1
dtoverlay=uart0
dtparam=uart0
dtoverlay=pwm-pi5
```

The original-motor application expects RP1 PWM0 at `/sys/class/pwm/pwmchip0`, and the encoder and start input on the RP1 GPIO device at `/dev/gpiochip4`. Check the controller identities on the running kernel. Linux can enumerate these devices differently on another installation. Once the expected PWM device is present, the [PWM setup script](setup-pwm.sh) exports channels 0–3 and grants the `pwm` group access to their settings. Create that group on the replacement system if needed and add the application user to it.

```bash
readlink -f /sys/class/pwm/pwmchip0/device/of_node
cat /sys/class/pwm/pwmchip0/npwm
gpiodetect
sudo sh config/pi5/setup-pwm.sh
```

The runner sets the individual frequencies and duty cycles. The [board connection table](../../schemes/README.md#board-connections-and-software-settings) ties these channels to the physical servo, light and bridge inputs.

## Second OTOS

Both floor sensors have I²C address `0x17`. The primary remains on I²C bus 1 on GPIO2 and GPIO3. For the secondary, use RP1 GPIO22 for SDA (header pin 15), GPIO23 for SCL (pin 16), 3.3 V on pin 17 and ground on pin 14. Enable the second controller in the Pi 5 section of `/boot/firmware/config.txt`.

```ini
dtoverlay=i2c3-pi5,pins_22_23,baudrate=100000
```

After reboot, use `i2cdetect -l` to identify the new adapter. Confirm address `0x17` on each adapter separately with the application stopped and the drive outputs disconnected. Use the Linux device number for the secondary in `--secondary-otos-bus`. The controller number in the overlay name can differ from the Linux device number. [Competition application settings](../../src/competition/#dual-floor-odometry)

## LiDAR driver

The prepared Pi used [Slamtec's ROS 2 driver at `24cc9b6d`](https://github.com/Slamtec/rplidar_ros/tree/24cc9b6dea97e045bda1408eaa867ce730fd3fc3) with its S3 launch adapted to the Pi's UART. It also declared a 15 Hz default in C++. The [parameter file](rplidar-s3-uart.yaml) expresses both settings as node parameters. It can be used with the pinned upstream source.

From the root of a ROS workspace, fetch that revision, build and source the driver.

```bash
mkdir -p src
git clone https://github.com/Slamtec/rplidar_ros.git src/rplidar_ros
git -C src/rplidar_ros checkout 24cc9b6dea97e045bda1408eaa867ce730fd3fc3
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select rplidar_ros
source install/setup.bash
```

With that workspace sourced, enter the Carltron repository root. Use the UART driver in its own terminal. If a service already owns the sensor, use that instance for the topic checks instead.

```bash
ros2 run rplidar_ros rplidar_node --ros-args --params-file config/pi5/rplidar-s3-uart.yaml
```

From another ROS terminal, check the node parameter and the scan topic.

```bash
ros2 param get /rplidar_node scan_frequency
ros2 topic info /scan --verbose
ros2 topic hz /scan
```

The parameter controls the driver's frequency setting and informs angular compensation. The measured rate and scan timestamps still matter to the application. The earlier scan-timing profile uses the message header with a +34 ms offset and reverse beam order. Recheck those settings if a different driver or connection is used.

## Camera libraries

The prepared system used Raspberry Pi's libcamera at `fe601eb6ffe02922ff980c60621dd79d401d9061` with libpisp 1.3.0. Build both before creating the application environment so its Python bindings and tuning files match the loaded library. On Ubuntu arm64, install the build tools and headers, then build libpisp first. [Raspberry Pi camera build guide](https://www.raspberrypi.com/documentation/accessories/camera-software.html) · [libpisp source and build instructions](https://github.com/raspberrypi/libpisp/tree/v1.3.0)

```bash
sudo apt install meson ninja-build pkg-config libboost-dev nlohmann-json3-dev \
    libyaml-dev libgnutls28-dev openssl liblttng-ust-dev libjpeg-dev libtiff-dev \
    libevent-dev libudev-dev pybind11-dev python3-dev python3-jinja2 python3-ply python3-yaml
git clone --branch v1.3.0 --depth 1 https://github.com/raspberrypi/libpisp.git
meson setup libpisp/build libpisp --buildtype=release --prefix=/usr/local \
    --libdir=lib/aarch64-linux-gnu -Dlogging=disabled
meson compile -C libpisp/build
sudo meson install -C libpisp/build
sudo ldconfig
export PKG_CONFIG_PATH="/usr/local/lib/aarch64-linux-gnu/pkgconfig${PKG_CONFIG_PATH:+:$PKG_CONFIG_PATH}"
pkg-config --modversion libpisp  # 1.3.0
```

The recorded libcamera configuration enables the PiSP and VC4 pipelines, their image-processing modules, Python bindings and V4L2 compatibility. Build it from the pinned Raspberry Pi source.

```bash
git clone https://github.com/raspberrypi/libcamera.git
git -C libcamera checkout fe601eb6ffe02922ff980c60621dd79d401d9061
cd libcamera
meson setup build-carltron --buildtype=release --prefix=/usr/local \
    --libdir=lib/aarch64-linux-gnu \
    -Dpipelines=rpi/vc4,rpi/pisp -Dipas=rpi/vc4,rpi/pisp \
    -Dpycamera=enabled -Dv4l2=enabled -Dgstreamer=disabled \
    -Dtest=false -Dlc-compliance=disabled -Dcam=enabled -Dqcam=disabled \
    -Ddocumentation=disabled
meson compile -C build-carltron
sudo meson install -C build-carltron
sudo ldconfig
cd ..
```

The application wrapper places `/usr/local` ahead of Ubuntu's library and Python directories. Confirm that `libcamera.__file__` under this environment resolves to the local binding. The recorded IMX219 PiSP tuning file is `/usr/local/share/libcamera/ipa/rpi/pisp/imx219.json`, with SHA-256 `6d247a35ff332b1d2140b8ee29fbd57d8986876c99c049e1d4d104d3c592690b`. Check the ring image using the [motor-disabled bench preview](../../docs/setup.md#checking-the-sensors-before-driving) after installing the stack.

## Optional systemd setup on a separate Pi

The [example units](systemd/) follow the startup sequence on the prepared Pi. PWM preparation runs first. The LiDAR service then starts the node with the [explicit UART parameters](rplidar-s3-uart.yaml), and the application starts after the LiDAR process. To check when the sensor is ready, inspect `/scan`. The [launcher](start.sh) selects the local camera libraries and passes the application arguments to the original-motor runner unchanged.

After completing the manual bench checks, copy [the example environment](robot.env.example) to `/etc/carltron/robot.env` and set its three paths to the checkout, virtual environment and ROS LiDAR workspace. The example uses `carl` as the application user. Substitute the actual account in each service instance name. The account needs access to the sensor devices and the four PWM channels.

```bash
sudo install -d /etc/carltron /usr/local/libexec
sudo install -m 0644 config/pi5/robot.env.example /etc/carltron/robot.env
sudoedit /etc/carltron/robot.env
sudo install -m 0755 config/pi5/start.sh /usr/local/libexec/carltron-start
sudo install -m 0755 config/pi5/setup-pwm.sh /usr/local/libexec/carltron-setup-pwm
sudo install -m 0644 -t /etc/systemd/system config/pi5/systemd/*.service
sudo systemctl daemon-reload
```

Start the LiDAR service first and check `/scan` as described above. On a bench with the wheels lifted and the existing runner stopped, start the application instance and check the physical input and outputs.

```bash
sudo systemctl start carltron-lidar@carl.service
# Confirm scan publication and rate before starting the application.
sudo systemctl start carltron-robot@carl.service
journalctl -u carltron-robot@carl.service -b --no-pager
```

The example uses the original-motor source defaults. The recorded service wrapper appended `--navigation-party-mode`, which changes obstacle confirmation and corner holds. For a particular recording, use the matching source and saved arguments as shown in the [setup guide](../../docs/setup.md#checking-a-recorded-launch-configuration). The integration trials used separate field packages.

The example files were verified offline for unit syntax and launcher arguments. Confirm startup and actuator behaviour on the rebuilt Pi before enabling the application at boot.

The [combined boot unit](systemd/carltron-competition@.service) uses the same PWM and LiDAR units. Its first command checks the combined profile without opening devices. Its start command launches the same profile with the physical input and no HTTP portal. Set `CARLTRON_SECONDARY_OTOS_BUS` to the verified Linux adapter and `CARLTRON_RUNS` to a recording directory writable by the service account. Set `CARLTRON_DEPTH_LEFT` and `CARLTRON_DEPTH_RIGHT` together when the fitted serial names differ. A measured secondary mount file or an updated camera and depth calibration can be supplied as `CARLTRON_SECONDARY_OTOS_PROFILE` or `CARLTRON_OBSTACLE_CALIBRATION`. [Combined release startup procedure](../../src/competition/current/)

## Restoring the radio controls

The prepared installation used two commands for radio state and a separate boot service. [Competition mode](radio/competition-mode) tells NetworkManager to turn Wi-Fi off and blocks Wi-Fi and Bluetooth with `rfkill`. The [boot service](radio/competition-radio-off.service) calls that command once during startup. Its systemd ordering places it after NetworkManager and any scheduled Bluetooth service. [Development mode](radio/dev-mode) disables the boot service and restores the radio state. The driving runner has its own units and physical start input.

The three files match the prepared Pi archive. Install them from the repository root on a separate Pi that uses systemd, NetworkManager and `rfkill`.

```bash
sudo install -m 0755 config/pi5/radio/competition-mode config/pi5/radio/dev-mode /usr/local/bin/
sudo install -m 0644 config/pi5/radio/competition-radio-off.service /etc/systemd/system/
sudo systemctl daemon-reload
```

Use the [local-console radio checks in the runbook](../../docs/operations/runbook.md#competition-and-development-radio-modes) to confirm both the current radio state and the boot setting. We checked the archived unit and both helper command sequences on a separate Linux environment with substitute commands. Check the actual radios after boot on the Pi.
