"""Longitudinal profiles transferred from the real-bay measurements."""

import math


APPROACH_SPEED = 0.15
STAGING_SPEED = 0.12
FORWARD_APPROACH_LIMIT_MPS = 0.95


def clamp(value, lo, hi):
    return max(lo, min(hi, value))


def approach_speed_cap(remaining, curvature, planner_cap, final_distance):
    available = max(0.0, remaining - final_distance)
    curvature = max(abs(curvature), 0.01)
    return min(planner_cap, math.sqrt(APPROACH_SPEED**2 + 2 * 0.60 * available),
               math.sqrt(0.95 / curvature), 1.30 / curvature)


def approach_brake_lead(speed):
    # Keep a higher-speed guard if a late pose correction bypasses the slow section.
    return max(0.003 + 0.065 * speed, 0.05 * speed + speed**2 / 4.0)


def wide_lane_alignment_cap(lateral_error, heading_error):
    error = max(abs(lateral_error) / 0.045, abs(heading_error) / math.radians(9))
    progress = clamp((1.0 - error) / 0.65, 0.0, 1.0)
    return progress * progress * (3.0 - 2.0 * progress)


def staging_speed_cap(remaining, final_distance, measured_speed, calibrated):
    reserve = 0.07 * max(0.0, measured_speed - STAGING_SPEED) if calibrated else 0.0
    available = max(0.0, remaining - final_distance - reserve)
    return math.sqrt(STAGING_SPEED**2 + 2 * (0.40 if calibrated else 0.45) * available)


def staging_stop_lead(speed):
    return 0.002 + 0.055 * speed


def trim_stop_lead(speed):
    # Short corrections need room for the launch transient as well as the brake delay.
    return max(staging_stop_lead(speed), 0.005 + 0.04 * speed + speed**2 / 1.6)


def arc_brake_lead(speed, yaw_rate, radius, dt):
    # Pilot stop model with the observed post-command yaw continuation.
    kinematic_lead = 0.05 * speed + speed**2 / (2 * 0.8)
    if yaw_rate >= 0.65:
        angular_lead = (0.055 + dt / 2) * yaw_rate * radius
        if 0.08 <= speed <= 0.18 and yaw_rate <= 1.45:
            return angular_lead
        return max(kinematic_lead, angular_lead)
    return kinematic_lead


def final_arc_brake_lead(speed, yaw_rate, radius, pose_age_s, adjustment_rad=0.0):
    """Estimate remaining travel from the pose timestamp through a loaded reverse stop."""
    # The saved turns give about 60 ms of equivalent rotation after PWM,
    # plus about 10 ms for publication and the actuator writer.
    rate = yaw_rate if yaw_rate >= 0.50 else speed / radius
    lead = rate * (0.070 + clamp(pose_age_s, 0.0, 0.035)) + adjustment_rad
    return radius * clamp(lead, math.radians(1.5), math.radians(16.0))


def target_model_duty(target, measured, dt, accel, integral, maximum, integrate, *, duty_ceiling=.33344):
    # Drive/Brake plant fit from the archived forward parking approaches.
    accel = clamp(accel, -1.8, 1.0)
    feedforward = (accel + 0.235802 + 6.357873 * target) / 12.439016
    error = target - measured
    trim = (0.40 if error < 0.0 else 0.24) * error + integral
    raw = feedforward + trim
    high = min(maximum, duty_ceiling)
    low = 0.0 if error < 0.0 else min(high, 0.095)
    if integrate and (raw <= high or error < 0.0) and (raw >= low or error > 0.0):
        integral = clamp(integral + 0.24 * error * dt, -0.05, 0.05)
    return clamp(raw, low, high), integral, feedforward, trim


class PrecisionVelocity:
    """Motion-qualified launch, fast release and bounded hold PI.

    Feedforward constants are starting hypotheses, not reverse calibration.
    Large downward changes after breakaway are permitted; upward effort stays
    slew-limited. This is separate from the older PWM experiment controller.
    """
    def __init__(self,mode,target,maximum=.60,*,loaded=False,acquisition_ceiling=None,soft_launch=False,
                 forward_approach=False,rolling_floor=0.,bumpless_launch=False,acquisition_slew=None):
        self.target_limit=FORWARD_APPROACH_LIMIT_MPS if forward_approach and mode=='brake' and not loaded else .25
        if mode not in ('coast','brake') or not 0<target<=self.target_limit:raise ValueError('Low-speed mode/target')
        if not 0<=rolling_floor<=maximum:raise ValueError('Rolling duty floor outside the output range')
        self.mode,self.target,self.maximum=mode,target,maximum
        self.loaded=loaded
        self.acquisition_ceiling=acquisition_ceiling
        self.acquisition_slew=acquisition_slew
        self.soft_launch=soft_launch
        self.bumpless_launch=bumpless_launch
        self.forward_approach=forward_approach
        self.rolling_floor=rolling_floor
        self.phase='acquire';self.last_output=0.;self.integral=0.;self.filtered=0.;self.still=0.;self.attempts=1

    def feedforward(self,target):
        return (.44+.20*target) if self.mode=='coast' else (.05+target/2.4)

    def retarget(self,target):
        if not 0<target<=self.target_limit:raise ValueError('Velocity target outside the configured range')
        if self.phase=='regulate':
            self.integral=clamp(self.integral+self.feedforward(target)-self.feedforward(self.target),0.,self.maximum)
        self.target=target

    def update(self,velocity,dt,displacement,*,motion_speed=None):
        if not all(math.isfinite(v) for v in (velocity,dt,displacement)) or not 0<dt<=.10:
            raise ValueError('Finite fresh velocity-loop input required')
        self.filtered+=(1-math.exp(-dt/.035))*(velocity-self.filtered)
        ff=self.feedforward(self.target)
        motion=motion_speed if (self.loaded or self.bumpless_launch) and motion_speed is not None else velocity
        error=self.target-self.filtered
        kp,ki=((.17,.25) if self.forward_approach else (.40,.45) if self.loaded
               else (.06,.18) if self.mode=='coast' else (.10,.25))
        if self.phase=='acquire' and motion>(.012 if self.loaded else .01) and displacement>.0005:
            self.phase='regulate';self.still=0.
            self.integral=(clamp(self.last_output-kp*error,0.,self.maximum)
                           if self.loaded or self.bumpless_launch else ff)
            if self.soft_launch:
                # Breakaway duty can be much higher than rolling duty.
                self.integral=min(self.integral,ff)
        if self.phase=='acquire':
            threshold=.47 if self.mode=='coast' else .06
            slew=self.acquisition_slew
            if slew is None:slew=.30 if self.last_output<threshold else .10 if self.loaded else .06
            request=self.last_output+slew*dt
        else:
            raw=self.integral+kp*error
            if (self.rolling_floor<raw<self.maximum or raw<=self.rolling_floor and error>0
                    or raw>=self.maximum and error<0):
                self.integral=clamp(self.integral+ki*error*dt,0.,self.maximum)
            if self.forward_approach:
                self.integral=clamp(self.integral,max(0.,ff-.02),min(self.maximum,ff+.02))
            request=self.integral+kp*error
            self.still=self.still+dt if abs(motion)<.006 else 0.
            if self.still>.40:
                self.phase='acquire';self.attempts+=1;self.still=0.
        request=clamp(request,self.last_output-1.5*dt,self.last_output+.30*dt)
        maximum=self.acquisition_ceiling if self.phase=='acquire' and self.acquisition_ceiling is not None else self.maximum
        floor=min(self.rolling_floor,self.last_output+.30*dt) if self.phase=='regulate' else 0.
        self.last_output=clamp(request,floor,maximum)
        return self.last_output


class LaneApproachControl:
    """Use the recorded preload and Drive/Brake policy after lane alignment."""

    def __init__(self, measured, position):
        speed = clamp(measured, APPROACH_SPEED, FORWARD_APPROACH_LIMIT_MPS)
        self.loop = PrecisionVelocity("brake", speed, 0.45, forward_approach=True, rolling_floor=0.095,
                                      bumpless_launch=True, acquisition_ceiling=0.18, acquisition_slew=0.26)
        self.position = position
        self.integral = 0.0
        self.policy = "baseline"
        self.loop.last_output = 0.10
        if measured > 0.04:
            self.loop.phase = "regulate"
            self.loop.integral = self.loop.last_output = self.loop.feedforward(speed)
            self.loop.filtered = measured

    def update(self, cap, measured, dt, position, selected, *, duty_ceiling=.33344):
        dt = clamp(dt, 0.001, 0.1)
        previous = self.loop.target
        ramp = APPROACH_SPEED if self.loop.phase == "acquire" else previous + 0.8 * dt
        target = min(cap, FORWARD_APPROACH_LIMIT_MPS, ramp)
        self.loop.retarget(target)
        if selected == "target-model" and self.loop.phase == "regulate" and 0.075 <= measured <= 1.15 and target >= 0.12:
            duty, self.integral, ff, _ = target_model_duty(
                target, measured, dt, (target-previous)/dt, self.integral, 0.45, True,
                duty_ceiling=duty_ceiling)
            self.loop.last_output = duty
            self.loop.integral = self.loop.feedforward(target)
            self.policy = "target-model"
        else:
            self.policy = "baseline"
            displacement = max(0.0, position - self.position)
            motion = measured if displacement >= 0.002 and measured >= 0.020 else 0.0
            duty = self.loop.update(measured, dt, displacement, motion_speed=motion)
        return target, duty


class ParkingDutyController:
    """Measured Drive/Brake rolling effort with a separate breakaway effort.

    Values are prospective settings from the v60 short-leg duty and speed
    traces. The straight curve has little data below 0.14 m/s. Its low end
    also uses the earlier rolling-hold measurements as a prior.
    """
    ARC_EFFORT={
        'reverse_entry_turn':(.150,.131),
        'parking_turn':(.120,.130),
        'unpark_turn':(.158,.140),
        'unpark_lane_turn':(.130,.125),
        'turnaround_forward':(.158,.140),
        'turnaround_reverse':(.120,.130),
    }
    STRAIGHT_POINTS=((.10,.093),(.12,.098),(.15,.105),(.20,.111),(.30,.126),(.40,.141))  # Upper points are pilot extrapolations.
    STAGING_POINTS=((.10,.093),(.12,.098),(.15,.105),(.20,.120),(.27,.156),
                    (.31,.180),(.40,.235),(.50,.295))

    def __init__(self,target,leg,*,launch_hold_ceiling=None,staging_ceiling=None,short_trim=False):
        self.loaded=leg in self.ARC_EFFORT
        if staging_ceiling is not None and (leg!='reverse_to_staging' or staging_ceiling not in (.30,.40,.50)):
            raise ValueError('Calibrated staging speed is available on the straight reverse only')
        self.staging_ceiling=staging_ceiling
        self.maximum_straight_speed=.40 if leg=='reverse_to_staging' else .30
        if staging_ceiling is not None:self.maximum_straight_speed=staging_ceiling
        self.launch_duty,self.arc_rolling_duty=self.ARC_EFFORT.get(leg,(.120,None))
        self.short_trim = short_trim
        if short_trim:
            self.launch_duty = .105
        self.acquisition_ceiling=launch_hold_ceiling if launch_hold_ceiling is not None else .22 if self.loaded else .18
        self.rolling_ceiling=self.acquisition_ceiling if staging_ceiling is None else {.30:.21,.40:.27,.50:.32}[staging_ceiling]
        self.launch_slew=.10 if self.loaded else .18
        self.phase='acquire';self.attempts=1
        self.last_output=self.launch_duty
        self.trim=0.;self.filtered=0.;self.still=0.
        self.acquisition_elapsed=0.;self.launch_position=None;self.rolling_elapsed=0.
        self.retarget(target)

    def retarget(self,target):
        limit=.20 if self.loaded else self.maximum_straight_speed
        if not math.isfinite(target) or not 0<target<=limit:
            raise ValueError('Parking velocity target outside the calibrated range')
        self.target=target

    def feedforward(self):
        if self.loaded:return self.arc_rolling_duty+.30*(self.target-.15)
        points=self.STAGING_POINTS if self.staging_ceiling is not None else self.STRAIGHT_POINTS
        for (s0,u0),(s1,u1) in zip(points,points[1:]):
            if self.target<=s1:
                return u0+(u1-u0)*clamp((self.target-s0)/(s1-s0),0.,1.)
        return points[-1][1]

    def update(self,velocity,dt,displacement,*,motion_speed=None):
        motion=velocity if motion_speed is None else motion_speed
        if not all(math.isfinite(v) for v in (velocity,dt,displacement,motion)) or not 0<dt<=.10:
            raise ValueError('Finite fresh parking velocity-loop input required')
        self.filtered+=(1-math.exp(-dt/.035))*(velocity-self.filtered)
        if self.launch_position is None:self.launch_position=displacement
        if self.short_trim and max(velocity, motion) > self.target + .025:
            self.phase = 'regulate'
            self.trim = min(0., self.trim)
            self.last_output = 0.0
            return self.last_output
        if self.phase=='acquire':
            if displacement-self.launch_position>=.0015 and (motion>.012 or velocity>.025):
                self.phase='regulate';self.still=0.;self.trim=0.
                self.rolling_elapsed=0.
            else:
                self.acquisition_elapsed+=dt
                increase=self.launch_slew*max(0.,min(dt,self.acquisition_elapsed-.06))
                self.last_output=min(self.acquisition_ceiling,self.last_output+increase)
                return self.last_output
        self.still=self.still+dt if abs(motion)<.006 else 0.
        if self.still>.40:
            self.phase='acquire';self.attempts+=1;self.acquisition_elapsed=0.
            self.launch_position=displacement;self.last_output=self.launch_duty
            return self.last_output
        error=self.target-self.filtered
        if error>0:
            # Let the measured rolling effort take over before adding torque.
            error*=min(1.,self.rolling_elapsed/.12)
        self.rolling_elapsed+=dt
        feedforward=self.feedforward()
        if self.staging_ceiling is None or not (
                (self.last_output>=self.rolling_ceiling and error>0) or (self.last_output<=0 and error<0)):
            self.trim=clamp(self.trim+.30*error*dt,-.025,.025)
        request=feedforward+clamp(.30*error+self.trim,-.045,.045)
        self.last_output=clamp(request,max(0.,self.last_output-1.5*dt),
                              min(self.rolling_ceiling,self.last_output+.60*dt))
        return self.last_output
