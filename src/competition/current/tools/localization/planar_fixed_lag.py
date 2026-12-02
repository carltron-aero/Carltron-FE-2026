"""Offline planar linear-Gaussian motion bank with wrapped yaw innovations.

State [x,y,yaw,vx,vy,yaw_rate], constant velocity with white acceleration.
Released observations can arrive late; replay is bounded to a fixed history.
No reference positions, file access or hardware in this module.
"""
from bisect import bisect_right
import os
import numpy as np

OPTIMIZED_SCALAR_UPDATE = os.environ.get("CARLTRON_OPTIMIZED_FILTER") == "1"
NATIVE_PLANAR_FILTER = os.environ.get("CARLTRON_NATIVE_PLANAR_FILTER")
if NATIVE_PLANAR_FILTER:
    from obstacle_bench.fast_planar_prediction import native_update, predict as native_predict


def wrap(a):return (a+np.pi)%(2*np.pi)-np.pi


class PlanarState:
    def __init__(self,t,pose,coordinated_turn=False,*,xy_accel_variance=9.):
        self.t=float(t);self.x=np.r_[pose,np.zeros(3)]
        self.coordinated_turn=coordinated_turn
        if not np.isfinite(xy_accel_variance) or xy_accel_variance<=0:
            raise ValueError('Positive XY acceleration variance required')
        self.xy_accel_variance=xy_accel_variance
        self.P=np.diag([.03**2,.03**2,np.radians(2)**2,.5**2,.5**2,1.**2])

    def copy(self):
        # No constructor work for snapshots: all fields are copied explicitly.
        k=object.__new__(PlanarState);k.t=self.t;k.coordinated_turn=self.coordinated_turn
        k.xy_accel_variance=self.xy_accel_variance
        k.x=self.x.copy();k.P=self.P.copy();return k

    def predict(self,t):
        if NATIVE_PLANAR_FILTER:
            return native_predict(self, t)
        dt=float(t)-self.t
        if dt< -1e-9:raise ValueError('Backwards prediction')
        if dt<=0:return
        F=np.eye(6);F[:3,3:]=np.eye(3)*dt
        result=F@self.x
        if self.coordinated_turn:
            omega=self.x[5];phi=omega*dt;J=np.array([[0.,-1.],[1.,0.]])
            R=np.cos(phi)*np.eye(2)+np.sin(phi)*J
            if abs(omega)<1e-5:
                A=dt*np.eye(2)+omega*dt*dt/2*J
                derivative=dt*dt/2*J-omega*dt**3/3*np.eye(2)
            else:
                A=np.sin(phi)/omega*np.eye(2)+(1-np.cos(phi))/omega*J
                derivative=(omega*dt*np.cos(phi)-np.sin(phi))/omega**2*np.eye(2)
                derivative+=(omega*dt*np.sin(phi)-(1-np.cos(phi)))/omega**2*J
            v=self.x[3:5]
            result[:2]=self.x[:2]+A@v;result[3:5]=R@v
            F[:2,3:5]=A;F[:2,5]=derivative@v
            F[3:5,3:5]=R;F[3:5,5]=dt*J@R@v
        variance=np.array([self.xy_accel_variance,self.xy_accel_variance,25.])
        i=np.arange(3);Q=np.zeros((6,6))
        Q[i,i]=variance*dt**3/3
        Q[i,i+3]=Q[i+3,i]=variance*dt**2/2
        Q[i+3,i+3]=variance*dt
        self.x=result;self.x[2]=wrap(self.x[2]);self.P=F@self.P@F.T+Q;self.t=float(t)

    def update(self,axes,z,R):
        if NATIVE_PLANAR_FILTER and native_update(self, axes, z, R):
            return
        R=np.asarray(R,float)
        if isinstance(axes,dict) and axes.get('pose_forward_velocity'):
            h=self.x[2];c,s=np.cos(h),np.sin(h);vx,vy=self.x[3:5]
            H=np.zeros((4,6));H[:3,:3]=np.eye(3);H[3,2]=-s*vx+c*vy;H[3,3:5]=[c,s]
            predicted=np.r_[self.x[:3],c*vx+s*vy];innovation=np.asarray(z,float)-predicted;innovation[2]=wrap(innovation[2])
        elif isinstance(axes,dict) and 'body_velocity_axis' in axes:
            axis=axes['body_velocity_axis']
            if axis not in (0,1):raise ValueError('Invalid body velocity axis')
            h=self.x[2];vx,vy=self.x[3:5];c,s=np.cos(h),np.sin(h)
            directions=np.array([[c,s],[-s,c]]);body=directions@self.x[3:5]
            H=np.zeros((1,6));H[0,2]=body[1] if axis==0 else -body[0];H[0,3:5]=directions[axis]
            innovation=np.asarray(z,float)-body[axis]
        elif isinstance(axes,dict):
            H=np.asarray(axes['matrix'],float)
            if H.ndim!=2 or H.shape[1]!=6 or not np.isfinite(H).all():raise ValueError('Invalid observation matrix')
            innovation=np.asarray(z,float)-H@self.x
            for i in axes.get('angular_rows',[]):innovation[i]=wrap(innovation[i])
        elif axes is None:
            # Rear axle lateral-velocity pseudo-measurement, not a wheel sensor.
            h=self.x[2];vx,vy=self.x[3:5]
            H=np.array([[0.,0.,-np.cos(h)*vx-np.sin(h)*vy,-np.sin(h),np.cos(h),0.]])
            innovation=np.array([np.sin(h)*vx-np.cos(h)*vy])
        else:
            axes=np.asarray(axes,int);z=np.asarray(z,float);H=np.eye(6)[axes];innovation=z-H@self.x
            for i,axis in enumerate(axes):
                if axis==2:innovation[i]=wrap(innovation[i])
        scalar=len(innovation)==1
        if R.shape!=(len(innovation),len(innovation)) or not np.isfinite(R).all() or (R[0,0]<=0 if scalar else np.linalg.eigvalsh(R).min()<=0):
            raise ValueError('Positive definite measurement covariance required')
        if scalar and OPTIMIZED_SCALAR_UPDATE:
            # With the optimal scalar Kalman gain the Joseph form reduces to
            # P - (P H.T)(P H.T).T / S. Reuse that projection for the pose.
            cross = self.P @ H[0]
            gain = cross / (H[0] @ cross + R[0, 0])
            self.x += gain * innovation[0]
            self.x[2] = wrap(self.x[2])
            posterior = self.P - np.outer(gain, cross)
            self.P = (posterior + posterior.T) / 2
            return
        S=H@self.P@H.T+R
        K=(self.P@H.T)/S[0,0] if scalar else np.linalg.solve(S,H@self.P).T
        A=np.eye(6)-K@H;self.x+=K@innovation;self.x[2]=wrap(self.x[2])
        self.P=A@self.P@A.T+K@R@K.T;self.P=(self.P+self.P.T)/2


class FixedLag:
    def __init__(self,t,pose,lag=.6,coordinated_turn=False,*,xy_accel_variance=9.):
        self.seed=PlanarState(t,pose,coordinated_turn,xy_accel_variance=xy_accel_variance);self.lag=lag
        self.rows=[];self.states=[];self.times=[];self.maximum_available=t
        self.dropped_late=0;self.rewinds=0;self.sequence=0

    def add(self,t,available,axes,z,R):
        return self._insert(t,available,((axes,z,R),))

    def add_same_time(self,t,available,observations):
        """Apply ordered EKF factors from one read and replay later history once."""
        if not observations:
            raise ValueError('At least one observation required')
        if t <= available-self.lag+1e-9:
            # At the history boundary trimming after the first observation can
            # change whether the following one is still admissible.
            accepted = True
            for axes,z,R in observations:
                accepted = self.add(t,available,axes,z,R) and accepted
            return accepted
        return self._insert(t,available,observations)

    def _insert(self,t,available,observations):
        if t>available+1e-9:raise ValueError('Unreleased sample')
        if available<self.maximum_available-1e-9:raise ValueError('Arrival order')
        self.maximum_available=available
        if t<self.seed.t-1e-9:self.dropped_late+=len(observations);return False
        rows=[]
        for axes,z,R in observations:
            self.sequence+=1
            rows.append(dict(t=float(t),axes=axes,z=z,R=R,seq=self.sequence))
        if self.times and t<self.times[-1]-1e-9:
            # The unchanged posterior prefix remains valid. Recompute only the
            # suffix affected by the newly inserted delayed observation.
            self.rewinds+=1;i=bisect_right(self.times,t)
            self.rows[i:i]=rows
            current=(self.states[i-1] if i else self.seed).copy()
            self.states=self.states[:i];self.times=self.times[:i];pending=self.rows[i:]
        else:
            self.rows.extend(rows)
            current=self.states[-1].copy() if self.states else self.seed.copy();pending=rows
        for r in pending:
            current.predict(r['t']);current.update(r['axes'],r['z'],r['R'])
            self.states.append(current.copy());self.times.append(current.t)
        before=bisect_right(self.times,available-self.lag)-1
        if before>=0:
            self.seed=self.states[before].copy()
            self.rows=self.rows[before+1:];self.states=self.states[before+1:];self.times=self.times[before+1:]
        return True

    def at(self,t):
        if t<self.seed.t-1e-9:raise ValueError('Outside fixed-lag history')
        i=bisect_right(self.times,t)-1
        current=(self.states[i] if i>=0 else self.seed).copy();current.predict(t);return current

    def output(self,t):
        if t<self.maximum_available-1e-9:raise ValueError('Future arrival')
        current=self.at(t)
        return [float(t),*current.x.tolist(),float(self.maximum_available)]
