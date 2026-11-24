# Appendix A. Annotated control source

[Engineering journal · Contents](../README.md#journal-contents)

The listings add explanatory comments to the validation controller at revision `8de7b26`. Each follows a measurement through to an action. For the current build, see the shorter excerpts on [command expiry](architecture.md#from-the-mission-command-to-the-pwm-outputs) and [gate selection](driving-strategy.md#building-a-route), and the measured [parallel-parking handoff](testing/field-2225a/).

## LiDAR motion compensation

As the scanner turns, the car moves. Projecting every beam from the same pose can make a straight wall look displaced or skewed. Each beam's index gives its order in the sweep. Multiplying that index by the interval between measurements gives the time since the sweep started. The worker looks up the odometry pose at that time and projects each return into field coordinates before fitting the walls. The vectorised calculation applies that correction to a whole sweep. [Measured wall-pair comparison](testing/lidar-motion.md)

[Assign each retained beam an acquisition time](https://github.com/carltron-aero/Carltron-FE-2026/blob/8de7b26e218774c835904f282e59f043ab907d02/src/prod/robot_core/perception.py#L11481-L11496)

```python
def _lidar_beam_point_times(
    start_t: float,
    reference_t: float,
    keep_indices: np.ndarray,
    range_count: int,
    time_increment: float,
    beam_time_order: str,
) -> np.ndarray:
    # Use indices in the original scan so discarded beams leave the timing intact.
    keep = np.asarray(keep_indices, dtype=float)
    if float(time_increment or 0.0) <= 0.0:
        # Beam timing is unavailable, so use the common sweep time.
        return np.full(keep.shape, float(reference_t), dtype=float)
    order = str(beam_time_order or "forward").strip().lower()
    if order == "reverse":
        # The last array element is the first beam acquired in this ordering.
        max_index = max(int(range_count) - 1, 0)
        return float(start_t) + (max_index - keep) * float(time_increment)
    return float(start_t) + keep * float(time_increment)
```

[Project using the beam poses and the field anchor](https://github.com/carltron-aero/Carltron-FE-2026/blob/8de7b26e218774c835904f282e59f043ab907d02/src/prod/robot_core/perception.py#L14993-L15009)

```python
    if not args.no_lidar_deskew and time_increment > 0.0 and ranges_kept.size:
        if bool(getattr(args, "lidar_vectorized_deskew", True)):
            # Interpolate one odometry pose per beam acquisition time.
            local_x, local_y, local_h = _poses_at_arrays_from_history(point_times, history, current_pose)
            # Rotate and translate those local poses by the fixed field anchor.
            anchor_h = math.radians(anchor.h)
            ca, sa = math.cos(anchor_h), math.sin(anchor_h)
            display_x = anchor.x + ca * local_x - sa * local_y
            display_y = anchor.y + sa * local_x + ca * local_y
            display_h = ((local_h + anchor.h + 180.0) % 360.0) - 180.0
            points_field_np = lidar_points_to_field_with_pose_arrays(
                points_lidar_np[:, 0],
                points_lidar_np[:, 1],
                display_x,
                display_y,
                display_h,
                args,
            )
            deskew_mode = "vectorized_worker"
```

If the data has no usable time interval between beams, the code uses one reference time for the whole sweep. The field anchor is the shift and rotation that line up the car's local motion estimate with the fixed map.

## Confirming a pillar colour

A second vote for red is useful only if it comes from a second observation. The camera and navigation loops run independently, so two requests can return the same frame, or a fresh request can retrieve a frame from before the car stopped. The two blocks below show what the validation-campaign controller admits during a colour-confirmation hold and how it prevents the same observation from supporting a pass twice.

[Screen each colour observation](https://github.com/carltron-aero/Carltron-FE-2026/blob/8de7b26e218774c835904f282e59f043ab907d02/src/prod/robot_core/navigation_global.py#L1013-L1034)

```python
def _color_confirmation_measurement_sample(measurement: dict, now: float, args) -> tuple[dict | None, str]:
    # Count a real observation at most once, even if the planner sees it again.
    measurement_id = str(measurement.get("measurement_id", "") or "")
    if not measurement_id:
        return None, "missing_id"
    if measurement_id in _HYBRID_STATE.color_confirmation_seen_measurement_ids:
        return None, "duplicate"
    if not bool(measurement.get("real_measurement", False)):
        return None, "not_real"
    request_t = _measurement_float(measurement, "request_t", 0.0)
    result_t = _measurement_float(measurement, "result_t", 0.0)
    start_t = float(_HYBRID_STATE.color_confirmation_start_t or 0.0)
    settle_t = float(_HYBRID_STATE.color_confirmation_settle_until_t or start_t)
    # Use observations from this hold, after the gain settling interval.
    if request_t > 0.0 and request_t < start_t:
        return None, "before_hold"
    if result_t > 0.0 and result_t < start_t:
        return None, "before_hold"
    if request_t > 0.0 and request_t < settle_t:
        return None, "gain_settle"
    # Reject old frames even when their requests belong to the current hold.
    max_age_ms = max(0.0, float(getattr(args, "navigation_color_confirmation_max_measurement_age_ms", 150.0)))
    age_ms = _measurement_float(measurement, "age_ms", float("nan"))
    if max_age_ms > 0.0 and (not math.isfinite(age_ms) or abs(age_ms) > max_age_ms):
        return None, "stale_frame"
```

[Record which accepted measurement has contributed](https://github.com/carltron-aero/Carltron-FE-2026/blob/8de7b26e218774c835904f282e59f043ab907d02/src/prod/robot_core/navigation_global.py#L4297-L4304)

```python
                # Retain the same ID in the vote history and the diagnostic trace.
                _HYBRID_STATE.color_confirmation_seen_measurement_ids.add(sample["measurement_id"])
                _HYBRID_STATE.color_confirmation_last_sample_key = sample["measurement_id"]
                _HYBRID_STATE.color_confirmation_samples.append(sample)
                _HYBRID_STATE.color_confirmation_all_samples.append(dict(sample))
                measurement_debug["last_measurement_id"] = sample["measurement_id"]
                measurement_debug["last_sample_label"] = sample["label"]
                sample_added_count += 1
            sample_added = sample_added_count > 0
```

The first block accepts only new camera observations. It checks when the car starts waiting for colour and whether the camera has had time to settle after a gain adjustment. The second block remembers which measurement IDs have already contributed so one observation cannot count twice. The driving chapter follows these steps for a recorded red sign.

## Choosing the Open route

One side probe can report a smaller gap simply because the car is off-centre. Adding the left and right clearances gives the corridor width when the car is aligned with the walls. Each valid measurement votes wide or narrow. Until enough votes agree, the adaptive planner keeps the outside line. A confirmed wide straight can use the inside line. [Open route strategy](driving-strategy.md#open-challenge-corridor) · [Measured route changes](testing/open-layout-matching.md#recorded-route-changes)

[Validate the lateral measurements and form a width estimate](https://github.com/carltron-aero/Carltron-FE-2026/blob/8de7b26e218774c835904f282e59f043ab907d02/src/prod/robot_core/perception.py#L11005-L11012)

```python
    # A width estimate needs enough returns on both walls.
    if left_count < min_points or right_count < min_points:
        return {"valid": False, "reason": "side_points_low", "left_count": left_count, "right_count": right_count}
    # Both terms are positive distances. Summing them cancels lateral offset.
    left_m = float(np.median(by[left]))
    right_m = float(np.median(-by[right]))
    gap_m = left_m + right_m
    if not math.isfinite(gap_m) or gap_m < 0.35 or gap_m > 1.35:
        return {"valid": False, "reason": "gap_invalid", "left_count": left_count, "right_count": right_count, "gap_m": gap_m}
    threshold = float(getattr(args, "free_race_inner_gap_threshold_m", 0.80) or 0.80)
```

[Require enough agreement to classify the straight](https://github.com/carltron-aero/Carltron-FE-2026/blob/8de7b26e218774c835904f282e59f043ab907d02/src/prod/robot_core/perception.py#L574-L597)

```python
def _free_race_inner_refresh_section(section_state: dict, args) -> None:
    far_count = int(section_state.get("far_count", 0) or 0)
    close_count = int(section_state.get("close_count", 0) or 0)
    samples = far_count + close_count
    section_state["samples"] = samples
    gaps = [float(value) for value in section_state.get("gaps_m", []) if value is not None]
    section_state["median_gap_m"] = float(np.median(np.asarray(gaps, dtype=float))) if gaps else None
    min_samples = max(1, int(getattr(args, "free_race_inner_gap_min_samples", 3)))
    consensus = max(0.50, min(1.0, float(getattr(args, "free_race_inner_gap_consensus", 0.70))))
    # Require the minimum number of samples before classifying the corridor.
    if samples < min_samples:
        section_state["classification"] = "unknown"
        section_state["confidence"] = 0.0
        return
    far_ratio = far_count / samples if samples else 0.0
    close_ratio = close_count / samples if samples else 0.0
    if far_ratio >= consensus:
        section_state["classification"] = "far"
        section_state["confidence"] = float(far_ratio)
    elif close_ratio >= consensus:
        section_state["classification"] = "close"
        section_state["confidence"] = float(close_ratio)
    else:
        section_state["classification"] = "unknown"
        section_state["confidence"] = max(float(far_ratio), float(close_ratio))
```

[Keep the outer lane until wide is confirmed](https://github.com/carltron-aero/Carltron-FE-2026/blob/8de7b26e218774c835904f282e59f043ab907d02/src/prod/robot_core/navigation_global.py#L373-L377)

```python
def _free_race_desired_entry(section: str, sections: dict, args) -> dict:
    classification = _free_race_section_classification(sections, section)
    # Move inside once the measured corridor is classified as wide.
    if classification == "far":
        return _free_race_lane_entry("inner_tight", args, "free_race_far_inner_tight", classification)
    return _free_race_outer_entry(args, f"free_race_{classification}_outer", classification)
```

The default threshold for a wide straight is 0.80 m. Once the planner has fixed the route, it aims for the next straight’s lane in the preceding corner so the car is lined up when it leaves the turn.

## Pure Pursuit steering

At a gate the route supplies a point the axle should pass through, but the servo needs an angle on every intervening tick. The first listing finds a target ahead along the sampled path. The next two express that target relative to the axle, find a circle tangent to the current heading and convert its curvature into a steering request. The distance along the path selects the target. The straight-line distance to it determines the circle.

[Pick a target along the sampled route](https://github.com/carltron-aero/Carltron-FE-2026/blob/8de7b26e218774c835904f282e59f043ab907d02/src/prod/robot_core/navigation_global.py#L4990-L4997)

```python
def _lookahead_point(path: list[dict], args, distance_m: float | None = None) -> dict:
    if not path:
        return {}
    # Distance here is measured along the path from the current route position.
    target = float(args.navigation_lookahead_m) if distance_m is None else float(distance_m)
    for point in path:
        if float(point["distance_m"]) >= target:
            return dict(point)
    # Use the final route sample when the path ends before the lookahead distance.
    return dict(path[-1])
```

[Calculate curvature in the vehicle frame](https://github.com/carltron-aero/Carltron-FE-2026/blob/8de7b26e218774c835904f282e59f043ab907d02/src/prod/robot_core/navigation_global.py#L5188-L5198)

```python
def _curvature_to_point(pose, target: dict) -> float:
    if not target:
        return 0.0
    dx = float(target["x"]) - float(pose.x)
    dy = float(target["y"]) - float(pose.y)
    h = math.radians(float(pose.h))
    # Rotate the target into the vehicle frame. Positive local Y means left.
    local_y = -math.sin(h) * dx + math.cos(h) * dy
    dist2 = dx * dx + dy * dy
    if dist2 <= 1e-6:
        return 0.0
    # The squared chord length sets the curvature for this lateral offset.
    return 2.0 * local_y / dist2
```

[Convert curvature to the signed steering request](https://github.com/carltron-aero/Carltron-FE-2026/blob/8de7b26e218774c835904f282e59f043ab907d02/src/prod/robot_core/perception.py#L5416-L5421)

```python
            wheelbase = float(getattr(args, "navigation_wheelbase_m", DEFAULT_ROBOT_WHEELBASE_M))
            max_steer = float(getattr(args, "navigation_max_steer_deg", DEFAULT_ROBOT_MAX_STEER_DEG))
            steering_sign = -1.0 if float(getattr(args, "drive_command_steering_sign", -1.0)) < 0.0 else 1.0
            curvature = float(navigation.get("curvature", 0.0) or 0.0) if reason == "ok" else 0.0
            # Convert path curvature into an axle steering angle and apply the travel limit.
            raw_steer = steering_sign * math.degrees(math.atan(curvature * max(wheelbase, 1e-6)))
            raw_steer = clamp(raw_steer, -max_steer, max_steer)
```

For a 0.30 m target chord and a 0.06 m lateral offset, the curvature calculation gives 1.33 per metre. With the wheelbase of 104 mm the corresponding steering magnitude is about 7.9° before the configured steering limit and actuator calibration.

## Speed feedback and drive PWM

These listings show how the validation-campaign controller uses speed feedback to calculate the duty it sends to the motor driver. Its starting estimate comes from the shaft encoder. At requests of 0.20 m/s or above it can use the speed measured by OTOS if the reading is recent. The controller uses the chosen measurement to correct the initial duty supplied by the drivetrain calibration.

[Choose feedback and retain the sample age](https://github.com/carltron-aero/Carltron-FE-2026/blob/8de7b26e218774c835904f282e59f043ab907d02/src/prod/robot_core/drivebase.py#L1294-L1319)

```python
    def _select_velocity_feedback(self, *, v_cmd: float, creep: bool, now: float) -> Tuple[float, str, Optional[float]]:
        # Start with shaft speed. Substitute floor speed when its sample qualifies.
        feedback = float(self.v_mps)
        source = "encoder"
        age_ms: Optional[float] = None
        if (
            bool(getattr(self.cfg, "external_velocity_feedback_enable", True))
            and (not creep)
            and abs(float(v_cmd)) >= max(0.0, float(getattr(self.cfg, "external_velocity_feedback_min_speed_mps", 0.20)))
        ):
            with self._timed_feedback_lock("select_velocity_feedback_read"):
                ext = self._external_velocity_filtered_mps
                ext_t = float(self._external_velocity_t)
                ext_source = self._external_velocity_source
            max_age_s = max(0.0, float(getattr(self.cfg, "external_velocity_feedback_max_age_s", 0.08)))
            if ext is not None and ext_t > 0.0:
                # The age check keeps delayed floor readings out of the speed loop.
                age_s = max(0.0, now - ext_t)
                if age_s <= max_age_s:
                    feedback = float(ext)
                    source = ext_source or "external"
                    age_ms = age_s * 1000.0

        with self._timed_feedback_lock("select_velocity_feedback_write"):
            self._feedback_mps = feedback
            self._feedback_source = source
            self._feedback_age_ms = age_ms
        return feedback, source, age_ms
```

[Apply signed throttle to the drive bridge](https://github.com/carltron-aero/Carltron-FE-2026/blob/8de7b26e218774c835904f282e59f043ab907d02/src/prod/robot_core/hw_pwm.py#L405-L420)

```python
def set_drive(throttle):
    #print("Drive Power: " + str(throttle))
    # The sign selects the PWM channel. Clear the other channel before driving.
    t = max(-1.0, min(1.0, float(throttle)))
    command_t = time.monotonic()
    if t > 0:
        set_fraction(PWM2_PATH, DRIVE_PERIOD_NS, 0.0)  # reverse off
        set_fraction(PWM3_PATH, DRIVE_PERIOD_NS, t)    # forward on
        _record_drive_state("drive", 0.0, t, throttle=t, command_t=command_t)
    elif t < 0:
        set_fraction(PWM3_PATH, DRIVE_PERIOD_NS, 0.0)  # forward off
        set_fraction(PWM2_PATH, DRIVE_PERIOD_NS, -t)   # reverse on
        _record_drive_state("drive", -t, 0.0, throttle=t, command_t=command_t)
    else:
        set_fraction(PWM2_PATH, DRIVE_PERIOD_NS, 0.0)
        set_fraction(PWM3_PATH, DRIVE_PERIOD_NS, 0.0)
        _record_drive_state("drive_zero", 0.0, 0.0, throttle=0.0, command_t=command_t)
```

The freshness window is 80 ms in those defaults. The PWM path clears the inactive drive channel before setting the active one. Braking uses a separate function.

In the packaged competition build, DriveBase checks optical or bridged onboard speed even at low requests, uses the rolling target model in forward motion and can switch out of Drive/Brake for a deliberate coast. The [measured calibration](testing/drivetrain.md#competition-speed-feedforward) gives the fit and field results. [Competition velocity and PWM policy](../src/competition/src/prod/robot_core/drivebase.py#L1427-L1519)

## Protective stops and recovery

An obstruction close to the bumper and a temporary loss of wall-based position can both require a stop, but the evidence for moving again differs. The first listing shows how a near-field LiDAR brake overrides planned speed. The next two show the validation-build localisation hold. Agreement across several scans can release it, and the validation-build timer can also release it without that agreement. Logging the reason let us reconstruct what happened in the two validation timeouts.

The competition motion process separately checks the age of the last accepted wall fit and the deadline of the drive command. Chapter 3 shows the actuator writer's deadline check and the conditions for returning to motion after a protective stop. [Current motion checks](architecture.md#time-limits-and-recovery)

[Override the requested speed during near-field braking](https://github.com/carltron-aero/Carltron-FE-2026/blob/8de7b26e218774c835904f282e59f043ab907d02/src/prod/robot_core/perception.py#L5795-L5803)

```python
            if active_brake_active:
                # Clear both route speed and direct duty before requesting full brake.
                can_drive = False
                command["reason"] = "collision_lidar_hard_brake"
                command["target_speed_mps"] = 0.0
                command["raw_target_speed_mps"] = 0.0
                command["direct_drive_power"] = None
                command["brake"] = True
                command["brake_level"] = 1.0
                command["brake_preserve_steering"] = False
```

[Release the hold when the scan window has settled](https://github.com/carltron-aero/Carltron-FE-2026/blob/8de7b26e218774c835904f282e59f043ab907d02/src/prod/robot_core/perception.py#L1965-L1969)

```python
            min_ready = now >= float(self.localization_hold.get("min_until_t", 0.0) or 0.0)
            # Release on the settled path once the dwell and scan agreement both pass.
            if min_ready and len(self.localization_hold_settle_window) >= settle_size and settled_count >= settle_required:
                self._release_localization_hold_locked("settled", now, args)
            else:
                self._refresh_localization_hold_locked(args, now)
```

[Record the separate timeout release](https://github.com/carltron-aero/Carltron-FE-2026/blob/8de7b26e218774c835904f282e59f043ab907d02/src/prod/robot_core/perception.py#L1297-L1304)

```python
        min_remaining = max(0.0, float(hold.get("min_until_t", 0.0) or 0.0) - now)
        timeout_remaining = max(0.0, float(hold.get("timeout_until_t", 0.0) or 0.0) - now)
        hold["min_remaining_s"] = min_remaining
        hold["timeout_remaining_s"] = timeout_remaining
        hold["remaining_s"] = timeout_remaining
        # Log timeout separately from a release supported by settled scans.
        if timeout_remaining <= 0.0:
            self._release_localization_hold_locked("timeout", now, args)
        return dict(self.localization_hold)
```

The clockwise Open run recorded a settled release. The two Obstacle timeouts released with zero settled scans. The counterclockwise Open run continued from LiDAR braking into the separate reverse and creep states.

[Return to contents](../README.md#journal-contents)
