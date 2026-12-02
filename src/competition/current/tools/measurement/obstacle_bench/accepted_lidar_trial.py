"""Mirror accepted midpoint fits and the matching full sweep to the observer."""

from pathlib import Path
import time

import numpy as np

from accepted_lidar_geometry import registered_rays
from bay_face_pose import fit_visible_bay_pose
from shadow_transport import ACCEPTED_LIDAR_CAPACITY, Mailbox


def parked_bay_support(metadata, ranges, bay):
    """Check the seeded pose against both measured bay references in this sweep."""
    origin, ray, distance = registered_rays(metadata, ranges)
    x, y = (origin+ray*distance[:, None]).T
    left, right, depth = bay
    outer = (left-.04 < x) & (x < right+.04) & (abs(y) <= .024)
    if np.count_nonzero(outer) < 12 or np.ptp(x[outer]) < .10:
        return False
    inset = (.018 < y) & (y < depth-.008)
    for face in (left, right):
        along = inset & (abs(x-face) <= .023)
        if np.count_nonzero(along) >= 8 and np.ptp(y[along]) >= .055:
            return True
    return False


def attach(worker, directory, seed, report, *, parked=None, stationary=None, bay_active=None, bay_pose=None):
    statistics = report["accepted_lidar_tap"] = dict(published=0, parked=0, dropped=0, without_geometry=0, error=None)
    try:
        mailbox = Mailbox(Path(directory), "accepted_lidar", capacity=ACCEPTED_LIDAR_CAPACITY)
    except (OSError, ValueError) as error:
        statistics["error"] = str(error)
        return None

    map_packet = worker.map_packet
    accept_result = worker.accept_result
    pending = {}
    local_results = report['bay_local_pose'] = []

    def publish(scan, stamp, midpoint, prior, pose, calibration, velocity_delta, *, bay_pose=False):
        ranges = np.asarray(scan['ranges'], dtype='<f4')
        metadata = {key: scan[key] for key in ('angle_min', 'angle_increment', 'time_increment', 'range_min', 'range_max')}
        metadata.update(midpoint=midpoint, received=time.monotonic(), map_generation=seed,
                        scan_receipt=scan['received'], stamp=stamp, pose=pose, prior=prior,
                        velocity_delta=velocity_delta, calibration=calibration, parked=bay_pose)
        if bay_pose and not parked_bay_support(metadata, ranges, parked):
            return
        sent = mailbox.put(metadata, (ranges,))
        statistics[("parked" if bay_pose else "published") if sent else "dropped"] += 1

    def packet(scan, stamp):
        fit_input = map_packet(scan, stamp)
        if statistics["error"] is None and "mid_prior" in fit_input and not fit_input["received_frame_fit"]:
            # A fit can be in flight while the next packet is considered.
            if len(pending) >= 2:
                del pending[next(iter(pending))]
            pending[scan["received"]] = fit_input
            if parked is not None and bay_active.value:
                # This tap supplies sign perception while stationary. It creates
                # neither an estimator observation nor navigation map authority.
                midpoint = fit_input['midpoint']
                at_rest = stationary.value
                prior = [*worker.seed_pose, 0., 0., 0.] if at_rest else fit_input['mid_prior']
                pose = prior[:3]
                try:
                    calibration = fit_input['calibration']['parameters']
                    metadata = {k:scan[k] for k in ('angle_min','angle_increment','time_increment','range_min','range_max')}
                    metadata.update(stamp=fit_input['stamp'],midpoint=midpoint,pose=pose,prior=prior,
                                    calibration=calibration,velocity_delta=(0.,0.))
                    origins, directions, ranges = registered_rays(metadata, np.asarray(scan['ranges'],dtype='<f4'))
                    measured = fit_visible_bay_pose(origins+directions*ranges[:,None], pose, parked)
                    if measured is not None and bay_active.value:
                        observation = dict(measured, midpoint=midpoint, available=time.monotonic(),
                                           generation=seed, stationary=bool(at_rest))
                        if len(local_results) < 280:
                            local_results.append(observation)
                        bay_pose.put(observation)
                        if at_rest and stationary.value and not statistics['published']:
                            refined = measured['pose']
                            publish(scan, fit_input['stamp'], midpoint, (*refined,0.,0.,0.), refined,
                                    calibration, (0.,0.), bay_pose=True)
                except (OSError, ValueError) as error:
                    statistics['error'] = str(error)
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
            publish(fit_input['scan'], fit_input['stamp'], midpoint, fit_input['mid_prior'], result['pose'],
                    fit_input['calibration']['parameters'], result['quality'].get('sweep_velocity_delta_mps', (0., 0.)))
        except (OSError, ValueError) as error:
            statistics["error"] = str(error)

    worker.map_packet = packet
    worker.accept_result = accept
    return mailbox
