"""Fail-closed recording-only checks. Not a hardware emergency-stop controller."""
import importlib.abc
import os
from pathlib import Path
import subprocess
import sys

FORBIDDEN_MODULES = {"drivebase", "hw_pwm", "robot_core.drivebase", "robot_core.hw_pwm",
                     "gpiozero", "lgpio", "pigpio", "RPi.GPIO"}


class NoActuatorImports(importlib.abc.MetaPathFinder):
    def find_spec(self, fullname, path=None, target=None):
        if any(fullname == name or fullname.startswith(name+".") for name in FORBIDDEN_MODULES):
            raise RuntimeError("Recording-only policy forbids actuator module: "+fullname)
        return None


def install_guard():
    for name in FORBIDDEN_MODULES:
        if name in sys.modules:
            raise RuntimeError("Actuator module already loaded: "+name)
    sys.meta_path.insert(0, NoActuatorImports())

    def audit(event, args):
        if event != "open" or not isinstance(args[0], (str, bytes, os.PathLike)):
            return
        path = os.fsdecode(args[0])
        mode = args[1] or ""
        flags = args[2] if len(args) > 2 else 0
        writing = any(c in mode for c in "wax+") or bool(flags & (os.O_WRONLY | os.O_RDWR | os.O_CREAT | os.O_TRUNC))
        if writing and ("/sys/class/pwm/" in path or "/sys/devices/" in path and "/pwm" in path):
            raise RuntimeError("Recording-only policy forbids PWM writes")
    sys.addaudithook(audit)


def pwm_state():
    root = Path("/sys/class/pwm/pwmchip0")
    return {str(n): {key: (root/f"pwm{n}"/key).read_text().strip()
            for key in ("period", "duty_cycle", "enable")} for n in range(4)}


def preflight(*, allow_active_brake=False):
    if sys.platform != "linux":
        raise RuntimeError("Live capture is Linux/Pi-only; use isolated tests on the PC")
    result = subprocess.run(["systemctl", "show", "midcmbfol.service", "-p", "ActiveState,MainPID"],
                            capture_output=True, text=True, check=True, timeout=5)
    state = dict(line.split("=", 1) for line in result.stdout.splitlines() if "=" in line)
    if state.get("ActiveState") != "inactive" or state.get("MainPID") != "0":
        raise RuntimeError("The production service is not inactive; do not share its sensors")
    pwm = pwm_state()
    zero = all(pwm[n]['duty_cycle'] == '0' for n in ('2', '3'))
    brake = all(pwm[n]['duty_cycle'] == pwm[n]['period'] == '50000' and pwm[n]['enable'] == '1' for n in ('2', '3'))
    if not zero and not (allow_active_brake and brake):
        raise RuntimeError("Motor PWM is not 0/0; recording-only will not change it")
    owners = []
    for proc in Path("/proc").glob("[0-9]*"):
        if proc.name == str(os.getpid()):
            continue
        try:
            for fd in (proc/"fd").iterdir():
                target = os.readlink(fd)
                if target.startswith(("/dev/i2c-", "/dev/video", "/dev/media", "/dev/gpiochip")):
                    owners.append({"pid": int(proc.name), "device": target})
        except (OSError, PermissionError):
            pass
    if owners:
        raise RuntimeError("Visible sensor/GPIO owners already exist: "+str(owners))
    return {"production_service": state, "pwm_before": pwm,
            "policy": "No DriveBase/LED imports, no PWM writes, no physical mission start",
            "limits": "Python guard is defense in depth, not a native-code sandbox or physical interlock"}


def assert_recording_config(args):
    if args.enable_drive_control or args.led_status or args.reset_tracking or args.calibrate_imu:
        raise RuntimeError("Unsafe settings in recording-only configuration")
