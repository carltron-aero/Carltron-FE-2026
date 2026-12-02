"""Mirror accepted midpoint fits and the matching full sweep to the observer."""

from pathlib import Path
import time

import numpy as np

from shadow_transport import ACCEPTED_LIDAR_CAPACITY, Mailbox


def attach(worker, directory, seed, report):
    statistics = report["accepted_lidar_tap"] = dict(published=0, dropped=0, without_geometry=0, error=None)
    try:
        mailbox = Mailbox(Path(directory), "accepted_lidar", capacity=ACCEPTED_LIDAR_CAPACITY)
    except (OSError, ValueError) as error:
        statistics["error"] = str(error)
        return None

    map_packet = worker.map_packet
    accept_result = worker.accept_result
    pending = {}

    def packet(scan, stamp):
        fit_input = map_packet(scan, stamp)
        if statistics["error"] is None and "mid_prior" in fit_input and not fit_input["received_frame_fit"]:
            # A fit can be in flight while the next packet is considered.
            if len(pending) >= 2:
                del pending[next(iter(pending))]
            pending[scan["received"]] = fit_input
        return fit_input

    def accept(result, available):
        accept_result(result, available)
        fit_input = pending.pop(result["received"], None)
        if statistics["error"] or not worker.scans[-1]["accepted"]:
            return
        if fit_input is None:
            statistics["without_geometry"] += 1
            return
        midpoint = result["measurement_t"]
        try:
            scan = fit_input['scan']
            ranges = np.asarray(scan['ranges'], dtype='<f4')
            metadata = {key: scan[key] for key in ('angle_min', 'angle_increment', 'time_increment', 'range_min', 'range_max')}
            sent = mailbox.put(dict(metadata, midpoint=midpoint, received=time.monotonic(),
                map_generation=seed, scan_receipt=result['received'], stamp=fit_input['stamp'],
                pose=result['pose'], prior=fit_input['mid_prior'],
                velocity_delta=result['quality'].get('sweep_velocity_delta_mps', (0., 0.)),
                calibration=fit_input['calibration']['parameters']), (ranges,))
        except (OSError, ValueError) as error:
            statistics["error"] = str(error)
        else:
            statistics["published" if sent else "dropped"] += 1

    worker.map_packet = packet
    worker.accept_result = accept
    return mailbox
