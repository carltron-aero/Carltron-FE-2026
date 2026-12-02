"""Read-only OTOS diagnostic snapshots, with a device-free default plan.

Register layout verified against SparkFun firmware at commit
5925ace0724377fe3d582b5f83ca31c820eff32d. No actuator imports, sensor reset,
calibration, configuration writes or unit setters. All original bytes remain.
The two burst reads are NOT asserted to describe one internal sensor sample.
"""
import argparse
import json
from pathlib import Path
import signal
import struct
import sys
import time

from otos_native import decode_pva

ADDRESS = 0x17
REQUESTS = ((0x00, 8), (0x0e, 1), (0x1f, 1), (0x1f, 19), (0x44, 24))


def decode_status(value):
    return dict(raw=value, warning_integrated_tilt=bool(value&1),
                warning_optical_tracking=bool(value&2), error_paa=bool(value&64),
                error_lsm=bool(value&128), reserved_bits=value&0x3c,
                is_comprehensive_validity_flag=False)


def decode_config(value):
    return dict(raw=value, lut_enabled=bool(value&1), accelerometer_enabled=bool(value&2),
                rotation_enabled=bool(value&4), measurement_variance_enabled=bool(value&8),
                reserved_bits=value&0xf0)


def decode_identity(raw):
    if len(raw)!=8 or raw[0]!=0x5f:
        raise ValueError('Not an expected OTOS identification/register block')
    ver=lambda value: dict(major=value>>4,minor=value&15)
    signed=lambda value:value-256 if value>127 else value
    return dict(product_id=raw[0],hardware=ver(raw[1]),firmware=ver(raw[2]),
        linear_scalar=1+signed(raw[4])*.001,angular_scalar=1+signed(raw[5])*.001,
        imu_calibration_remaining=raw[6], reset_register=raw[7], raw_hex=raw.hex())


def decode_pva_status(raw):
    if len(raw)!=19:
        raise ValueError('Expected status plus one 18-byte PVA burst')
    p,v,a=decode_pva(raw[1:])
    return dict(status=decode_status(raw[0]),position_m_deg=p,
                velocity_mps_dps=v,acceleration_mps2_dps2=a)


def decode_internal(raw):
    if len(raw)!=24:
        raise ValueError('Expected 12 raw IMU bytes plus 12 PAA burst bytes')
    imu=struct.unpack('<6h',raw[:12])
    # Only delta layouts are verified in the manufacturer firmware. Do not name
    # opaque fields as SQUAL/shutter without a verified PAA register description.
    dx,dy=struct.unpack_from('<hh',raw,14)
    return dict(lsm6dso=dict(gyro_xyz_signed_counts=imu[:3],accel_xyz_signed_counts=imu[3:]),
        paa5160=dict(delta_xy_signed_counts=[dx,dy],burst_hex=raw[12:].hex(),
            opaque_prefix_hex=raw[12:14].hex(),opaque_diagnostic_tail_hex=raw[18:24].hex()),
        firmware_sample_interval_s=None,firmware_sample_sequence=None,
        counts_are_cumulative_since_host_read=False,
        host_poll_interval_must_not_be_used_as_delta_time=True,
        latest_snapshot_only_not_lossless_internal_history=True)


def read_block(driver,register,length,*,clock=time.monotonic_ns):
    if (register,length) not in REQUESTS:
        raise ValueError('Read outside diagnostic allowlist')
    before=clock()
    raw=bytes(driver.read_block(ADDRESS,register,length))
    after=clock()
    if len(raw)!=length:
        raise ValueError('Short diagnostic read')
    return dict(register=register,length=length,before_ns=before,after_ns=after,raw_hex=raw.hex()),raw


def read_snapshot(driver,*,clock=time.monotonic_ns):
    pmeta,praw=read_block(driver,0x1f,19,clock=clock)
    imeta,iraw=read_block(driver,0x44,24,clock=clock)
    return dict(kind='otos_diagnostic_snapshot',reads=[pmeta,imeta],
                pva=decode_pva_status(praw),internal=decode_internal(iraw),
                two_reads_share_internal_sample=False,
                status_pva_exact_internal_atomicity_proven=False)


def read_pva_snapshot(driver, *, clock=time.monotonic_ns):
    metadata, raw = read_block(driver, 0x1f, 19, clock=clock)
    return dict(kind='otos_pva_snapshot', reads=[metadata], pva=decode_pva_status(raw),
                status_pva_exact_internal_atomicity_proven=False)


def read_owner_snapshot(driver,pva_raw,pva_metadata,*,clock=time.monotonic_ns):
    """Reuse the existing owner's PVA read; add only status + internal bytes."""
    if len(pva_raw)!=18:
        raise ValueError('Existing PVA burst must contain 18 bytes')
    smeta,status=read_block(driver,0x1f,1,clock=clock)
    imeta,internal=read_block(driver,0x44,24,clock=clock)
    return dict(kind='otos_diagnostic_snapshot',owner='classical_suite.OTOSTelemetry',
        existing_pva_read={k:v for k,v in pva_metadata.items() if k!='raw'},
        existing_pva_hex=bytes(pva_raw).hex(),reads=[smeta,imeta],
        pva=decode_pva_status(status+bytes(pva_raw)),internal=decode_internal(internal),
        extra_pva_reads=0,two_reads_share_internal_sample=False,
        status_pva_exact_internal_atomicity_proven=False)


def plan():
    return dict(mode='PLAN_ONLY',device_opened=False,motor_commands=False,
        reset_or_configuration_writes=False,address_hex=hex(ADDRESS),
        startup_reads=[dict(register_hex='0x00',length=8),dict(register_hex='0x0e',length=1)],
        snapshot_reads=[dict(register_hex='0x1f',length=19),dict(register_hex='0x44',length=24)],
        snapshot_bytes=43,recommended_initial_rate_hz=20,
        extra_pva_owner_during_driving_allowed=False,
        integration_requirement='For driving, use the existing sensor owner/shared bus lock; do not run a second independent reader.',
        qualification='Internal PAA snapshots are diagnostic, not lossless integrated odometry. No sample clock/sequence is exposed by these registers.')


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--live-readonly',action='store_true')
    parser.add_argument('--exclusive-sensor-owner',action='store_true')
    parser.add_argument('--output',type=Path)
    parser.add_argument('--seconds',type=float,default=20)
    parser.add_argument('--rate-hz',type=float,default=20)
    parser.add_argument('--bus', type=int, choices=(1, 3), default=1)
    parser.add_argument('--pva-only', action='store_true',
                        help='Read only status, position, velocity and acceleration during sampling')
    parser.add_argument('--until-signal', action='store_true',
                        help='Record the dedicated secondary PVA stream until SIGINT or SIGTERM')
    args=parser.parse_args()
    if not args.live_readonly:
        print(json.dumps(plan(),indent=2));return 0
    if not args.exclusive_sensor_owner or args.output is None:
        parser.error('Live reading requires an explicit exclusive sensor owner and a new output path')
    secondary_pva = args.bus == 3 and args.pva_only
    max_rate = 150 if secondary_pva else 50
    if not 0<args.seconds<=120 or not 1<=args.rate_hz<=max_rate:
        parser.error(f'Diagnostic bounds: 0..120 seconds, 1..{max_rate} Hz')
    if args.until_signal and not secondary_pva:
        parser.error('--until-signal requires the dedicated secondary PVA stream')
    if sys.platform!='linux':
        parser.error('Live sensor transport is Linux-only')
    # No robot code, PWM, GPIO, camera, reset, calibration or configuration API.
    import qwiic_i2c
    if args.output.exists():
        parser.error('Refusing to overwrite an existing recording')
    driver = qwiic_i2c.getI2CDriver(iBus=args.bus)
    snapshot = read_pva_snapshot if args.pva_only else read_snapshot
    count=errors=0
    stopping = False

    def stop(_signum, _frame):
        nonlocal stopping
        stopping = True

    signal.signal(signal.SIGTERM, stop)
    with args.output.open('x',encoding='utf-8',buffering=1) as handle:
        def emit(row):handle.write(json.dumps(row,allow_nan=False)+'\n')
        identity_meta,identity=read_block(driver,0x00,8)
        config_meta,config=read_block(driver,0x0e,1)
        emit(dict(kind='diagnostic_start',mode='LIVE_READ_ONLY',device_opened=True,
                  bus=args.bus, pva_only=args.pva_only,
                  requested_rate_hz=args.rate_hz,requested_seconds=None if args.until_signal else args.seconds,
                  identity_read=identity_meta,
                  identity=decode_identity(identity),config_read=config_meta,config=decode_config(config[0])))
        end=time.monotonic()+args.seconds
        next_t=time.monotonic()
        try:
            while not stopping and (args.until_signal or time.monotonic()<end):
                try:
                    emit(snapshot(driver));count+=1
                except (OSError,ValueError) as error:
                    errors+=1;emit(dict(kind='read_error',at_ns=time.monotonic_ns(),message=str(error)))
                next_t+=1/args.rate_hz
                wait=next_t-time.monotonic()
                if wait>0:time.sleep(wait)
                else:next_t=time.monotonic()
        except KeyboardInterrupt:
            emit(dict(kind='user_interrupted',at_ns=time.monotonic_ns()))
        finally:
            emit(dict(kind='diagnostic_end',samples=count,errors=errors,motor_commands_sent=False,
                      sensor_configuration_changed=False))
    print(json.dumps(dict(output=str(args.output),samples=count,errors=errors)))
    return 0


if __name__=='__main__':raise SystemExit(main())
