"""Separate local motion from field alignment when translation is qualified."""
import numpy as np

from lidar_otos_causal_core import wrap


class ContinuousPose:
    """Transport with local odometry and gradually correct its field alignment."""
    def __init__(self):
        self.local = self.previous_map = self.pose = self.local_time = None
        self.rejected_increments = 0

    def update(self, sample, mapped, *, translation_qualified=True):
        local = np.array([sample.x,sample.y,np.radians(sample.h)])
        target = np.asarray(mapped[1:4])
        if self.pose is None or not translation_qualified:
            self.pose = target.copy()
        else:
            dt = mapped[0]-self.previous_map[0]
            sensor_dt = sample.t-self.local_time
            delta = local-self.local
            delta[2] = wrap(delta[2])
            if (0 < sensor_dt <= .12 and np.linalg.norm(delta[:2]) <= 2.5*sensor_dt+.004
                    and abs(delta[2]) <= 6*sensor_dt+.02):
                angle = self.pose[2]-self.local[2]
                c,s = np.cos(angle),np.sin(angle)
                self.pose += [c*delta[0]-s*delta[1],s*delta[0]+c*delta[1],delta[2]]
            else:
                self.rejected_increments += 1
                map_delta = target-self.previous_map[1:4]
                map_delta[2] = wrap(map_delta[2])
                self.pose += map_delta
            weight = -np.expm1(-max(0.,dt)/.40)
            innovation = target-self.pose
            innovation[2] = wrap(innovation[2])
            self.pose += weight*innovation
            self.pose[2] = wrap(self.pose[2])
        self.local = local
        self.local_time = sample.t
        self.previous_map = np.asarray(mapped[:4])
        return [mapped[0],*self.pose,*mapped[4:7]]


class QualifiedContinuousPose:
    """Limit smoothing to the low-speed range tested with usable local motion."""
    def __init__(self):
        self.continuity = ContinuousPose()
        self.previous_qualified = False

    def update(self, sample, mapped, *, translation_qualified):
        speed = np.hypot(mapped[4],mapped[5])
        weight = float(np.clip((.65-speed)/.20,0.,1.))
        use_local = translation_qualified and weight>0.
        row = self.continuity.update(sample,mapped,
                                     translation_qualified=use_local and self.previous_qualified)
        self.previous_qualified = use_local
        if not use_local:
            return mapped[:7]
        offset = np.asarray(row[1:4])-mapped[1:4]
        size = np.linalg.norm(offset[:2])
        if size>.025:
            offset[:2] *= .025/size
        offset[2] = np.clip(wrap(offset[2]),-np.radians(2.),np.radians(2.))
        pose = np.asarray(mapped[1:4])+weight*offset
        pose[2] = wrap(pose[2])
        return [mapped[0],*pose,*mapped[4:7]]
