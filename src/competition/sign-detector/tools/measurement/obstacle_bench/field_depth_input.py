"""Read verified native range packets from a SEN0581 module."""

import re
import time

from sen0581 import Parser


def depth(stream, stop, device):
    import serial
    parser = Parser()
    with serial.Serial(port=device, baudrate=3_000_000, timeout=.05, write_timeout=.3, exclusive=True) as port:
        # A cold-booted module may ignore commands without the initial
        # serial-open transition. Keep the control lines low during capture.
        port.dtr = port.rts = False

        def send(command):
            payload = (command + "\r").encode("ascii")
            if port.write(payload) != len(payload):
                raise OSError("Incomplete SEN0581 command")

        def read_unit():
            send("AT+UNIT?")
            deadline = time.monotonic() + .45
            response = bytearray()
            while time.monotonic() < deadline:
                response.extend(port.read(min(max(port.in_waiting, 1), 65536)))
                match = re.search(rb"\+UNIT[=:][ \t]*(\d+)\r?\n", response)
                if match:
                    return int(match[1]), match[0].decode("ascii").strip()
            return None, response[:160].decode("ascii", errors="replace").strip()

        port.reset_input_buffer()
        try:
            for command in ("AT+DISP=1", "AT+BINN=1", "AT+UNIT=0", "AT+FPS=19", "AT+ISP=1"):
                send(command)
                if stop.wait(.12):
                    return
                port.read(min(port.in_waiting, 65536))
            unit, reply = read_unit()
            if unit is None:
                unit, reply = read_unit()
            stream.details.update(unit_confirmed=unit == 0, unit_response=reply, actual_unit=unit)
            if unit != 0:
                raise RuntimeError('SEN0581 range unit could not be verified')
            send("AT+DISP=2")
            stream.details.update(port=device, requested_unit=0, requested_fps=19, native_transport="USB packet")
            last_frame = time.monotonic()
            while not stop.is_set():
                data = port.read(min(max(port.in_waiting, 1), 65536))
                stamp = time.monotonic_ns()
                for frame in parser.feed(data):
                    if frame.width != 100 or frame.height != 100:
                        continue
                    last_frame = stamp * 1e-9
                    stream.write(stamp, (frame.packet,), frame_id=frame.frame_id, width=frame.width,
                                 height=frame.height, exposure_code=frame.exposure_code)
                if stamp * 1e-9 - last_frame >= .60:
                    raise RuntimeError('SEN0581 did not deliver a valid frame')
        finally:
            stream.details.update(accepted_packets=parser.accepted, bad_packets=parser.bad_packets)
            send("AT+DISP=1")
