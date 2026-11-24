import csv
from pathlib import Path
import queue
import threading
import time


def basic_logging(logger, shared):
    """Keep the timing trace and a small phase row with the original command age."""
    fields = ('t', 'race_phase', 'race_navigation_start_t', 'race_full_gate_pass_count',
              'cmd_source', 'cmd_reason', 'cmd_command_age_ms', 'cmd_control_tick_gap_ms',
              'control_payload_refresh_mode')

    def open_logs():
        path = Path(logger.args.drive_debug_log)
        path.parent.mkdir(parents=True, exist_ok=True)
        logger.drive_log_file = path.open('w', newline='')
        logger.drive_log_writer = csv.DictWriter(logger.drive_log_file, fieldnames=fields)
        logger.drive_log_writer.writeheader()
        logger.drive_trace_file = path.with_name('drive_debug_commands.csv').open('w', newline='')
        logger.drive_trace_writer = csv.DictWriter(logger.drive_trace_file, fieldnames=logger.TRACE_FIELDS)
        logger.drive_trace_writer.writeheader()
        logger.drive_log_last_flush_t = time.monotonic()
        logger.drive_log_queue = queue.Queue(maxsize=int(logger.args.drive_control_rate*10))
        logger.drive_log_stop.clear()
        logger.drive_log_thread = threading.Thread(target=logger._drive_debug_log_worker, daemon=True)
        logger.drive_log_thread.start()

    def detail(_loop_start, command, _telemetry, _after_command, submitted, _slept):
        race = shared.race_timing_snapshot()
        return dict(t=submitted, race_phase=race.get('phase'), race_navigation_start_t=race.get('navigation_start_t'),
                    race_full_gate_pass_count=race.get('full_gate_pass_count'), cmd_source=command.get('source'),
                    cmd_reason=command.get('reason'), cmd_command_age_ms=command.get('command_age_ms'),
                    cmd_control_tick_gap_ms=command.get('control_tick_gap_ms'), control_payload_refresh_mode='light')

    logger._open_drive_debug_log = open_logs
    logger._build_drive_debug_row = detail

