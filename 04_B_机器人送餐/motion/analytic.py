"""Experimental analytic Go2 foot-trajectory IK and attitude compensation.

Not Unitree firmware or pretrained RL. All movement is joint-torque/contact-driven.
"""
import math
import numpy as np


class AnalyticController:
    def __init__(self):
        self.names=[f'{leg}_{joint}_joint' for leg in ('FR','FL','RR','RL') for joint in ('hip','thigh','calf')]
        self.height=.30
        self.period=.9
        self.duty=.60
        self.lift=.05
        self.velocity_estimate=np.zeros(3)
        self.previous_gyro=np.zeros(3)
        self.imu_initialized=False
        self.yaw_rate=0.
        self.velocity_integral=np.zeros(2)
        self.yaw_integral=0.
        self.default=np.concatenate([self.ik(0,side*.0955,-self.height,side) for side in (-1,1,-1,1)]).astype(np.float32)
        self.config=dict(controller='experimental_analytic_go2_ik_pd',controller_joint_names=self.names,
                         kp=80.,kd=3.,action_scale=1.,control_decimation=5)

    @staticmethod
    def ik(x,y,z,side):
        l1=l2=.213;d=side*.0955
        length=math.sqrt(max(.001,y*y+z*z-d*d))
        hip=math.atan2(z,y)-math.atan2(-length,d)
        hip=(hip+math.pi)%(2*math.pi)-math.pi
        c=np.clip((x*x+length*length-l1*l1-l2*l2)/(2*l1*l2),-1.,1.)
        calf=-math.acos(float(c))
        thigh=math.atan2(-x,length)-math.atan2(l2*math.sin(calf),l1+l2*math.cos(calf))
        return np.array([hip,thigh,calf])

    def targets(self,time,command,rotation):
        vx,vy,wz=np.asarray(command,dtype=float)
        moving=np.linalg.norm([vx,vy,wz])>.005
        if moving:
            self.velocity_integral=np.clip(self.velocity_integral+1.5*.01*(np.array([vx,vy])-self.velocity_estimate[:2]),-.08,.08)
            # Limit narrowed from +-0.5 to +-0.05: at wz=0.2 the old clamp allowed
            # tracked_wz to reach 0.7 (3.5x overshoot) and that excess was never
            # shed while the command stayed active.
            self.yaw_integral=float(np.clip(self.yaw_integral+1.5*.01*(wz-self.yaw_rate),-.05,.05))
        else:
            # Decay instead of a hard reset: zeroing the integrators the instant the
            # command stops removes turning authority abruptly and yaw cannot be held.
            self.velocity_integral*=.98
            self.yaw_integral*=.98
        # Body attitude feedback only. Foot targets oppose measured roll/pitch; no global root XY/height servo is used.
        roll=math.atan2(rotation[2,1],rotation[2,2])
        pitch=math.asin(float(np.clip(-rotation[2,0],-1,1)))
        # Pitch/roll feed-forward is gated on the command: with vx=0 a residual
        # velocity_estimate would otherwise build a standing +-0.10 rad bias, which
        # tilts every foot by ~height*sin(0.10)~0.03 m and drives creep.
        if abs(vx)>.005:
            pitch+=float(np.clip(.8*(vx-self.velocity_estimate[0]),-.10,.10))
        if abs(vy)>.005:
            roll-=float(np.clip(.8*(vy-self.velocity_estimate[1]),-.10,.10))
        cr,sr=math.cos(roll),math.sin(roll);cp,sp=math.cos(pitch),math.sin(pitch)
        rx=np.array([[1,0,0],[0,cr,-sr],[0,sr,cr]])
        ry=np.array([[cp,0,sp],[0,1,0],[-sp,0,cp]])
        tilt=ry@rx
        # Turning closed-loop gain: metres of foot-placement shift per rad/s of
        # yaw-rate error. The shift is yaw_gain*yaw_err*|t| with |t|~0.240 m, not
        # yaw_gain*yaw_err alone. Measured history against a ~0.18 rad/s command:
        #   v1 (0.1) -> 0.0047 m shift, 0.0047 rad/s measured
        #   v2 (0.2) -> 0.0067~0.0087 rad/s
        #   v3 (0.1) -> 0.0047 rad/s but forward efficiency 13% -> 84%
        #   v4 (differential, 0.15) -> falsified: trot swings one left + one right
        #        leg simultaneously, so opposite strides cancel under the rigid
        #        body constraint and only sideways drift remains.
        #   v5 (1.2) -> FALLEN. Shift 0.0562 m exceeded the kp=80/kd=3 footprint
        #        tracking envelope: base_height collapsed to 0.079 m (nominal
        #        0.32~0.33), fault_latched=fallen_or_body_collision on 102/382
        #        samples, motion_ready=false, generation advanced 7 -> 180.
        # Reverted to 0.5: shift 0.0234 m, still not clipped by +-0.08, and it is
        # the largest value never yet measured in a clean standing run.
        yaw_gain=0.5
        targets=[]
        for leg,(hx,side,phase_offset) in enumerate(((.1934,-1,0),(.1934,1,.5),(-.1934,-1,.5),(-.1934,1,0))):
            hy=side*.0465;d=side*.0955
            phase=(time/self.period+phase_offset)%1
            tracked_v=np.array([vx,vy])+self.velocity_integral
            tracked_wz=wz+self.yaw_integral
            # Turning channel is physically normalised, so the ideal gain is 1.0:
            # with the stance foot anchored, stride=wz*t*period*duty integrates to
            # exactly the commanded yaw rate. wz=0.2 then gives |stride|=0.026 m
            # (~0.2 rad/s), far below the +-0.20 stride clip; the old 4.0 inflated
            # it to 0.104 m, twice lift=0.05 m, and caused scuffing instead of turn.
            wz_gain=1.0
            velocity=np.array([tracked_v[0]-wz_gain*tracked_wz*(hy+d),tracked_v[1]+wz_gain*tracked_wz*hx])
            stride=velocity*self.period*self.duty
            stride=np.clip(stride,-.20,.20)
            offset=np.zeros(2);lift=0.
            if moving:
                if phase<self.duty:
                    offset=stride*(.5-phase/self.duty)
                else:
                    u=(phase-self.duty)/(1-self.duty)
                    blend=u*u*(3-2*u)
                    offset=stride*(-.5+blend)
                    lift=self.lift*math.sin(math.pi*u)
            # Raibert-style velocity-error foot placement, estimated only from
            # simulated IMU observations. No root pose/velocity servo.
            placement=np.clip(.2*(self.velocity_estimate[:2]-np.array([vx,vy])),-.04,.04)
            # Turning closed loop. Same Raibert convention as the vx term above: the
            # placement shift is a LANDING offset, and the body is displaced opposite
            # to it during stance (foot fixed on ground, body = foot - offset). So to
            # raise the body's yaw rate the landing point must move along -v_t, where
            # v_t is the tangential foot velocity L65 prescribes for +wz, i.e.
            # v_t = (-wz*(hy+d), +wz*hx). Hence the correction is -yaw_err*v_t with
            # yaw_err = wz - yaw_rate; equivalently +yaw_gain*(yaw_rate-wz)*t.
            # yaw_err>0 (lagging the command) therefore increases the turning moment,
            # yaw_err<0 (overturning) fights it - negative feedback, not positive.
            yaw_err=float(np.clip(wz-self.yaw_rate,-.5,.5))
            tangential=np.array([-(hy+d),hx])
            # Limit narrowed from +-0.08 to +-0.025. Measured at yaw_gain=0.5 with
            # the old +-0.08 ceiling: command 0.197 rad/s produced 0.184 rad/s
            # measured (93.7% achievement) and a healthy 41.7 deg net turn, BUT
            # 101/2199 frames latched fault_latched/physics_valid=false with
            # base_height collapsing to 0.0772 m, which reset the generation and
            # cancelled the in-flight delivery. The arithmetic explains it: at the
            # old ceiling a saturated yaw_err=0.5 gives shift = 0.5*0.5*0.24 =
            # 0.060 m, past the 0.056 m envelope that already fell at yaw_gain=1.2.
            # +-0.025 binds only above yaw_err=0.208, so the 0.0234 m operating
            # point that measured clean stays untouched while the startup transient
            # that used to throw the body over is now clipped.
            placement=placement+np.clip(-yaw_gain*yaw_err*tangential,-.025,.025)
            neutral=np.array([hx+offset[0]+placement[0],hy+d+offset[1]+placement[1],-self.height+lift])
            foot=tilt@neutral-np.array([hx,hy,0.])
            q=self.ik(*foot,side)
            # Match the model's physical position limits; torque envelope applies later.
            lower=[-1.0472,-1.5708 if hx>0 else -.5236,-2.7227]
            upper=[1.0472,3.4907 if hx>0 else 4.5379,-.83776]
            targets.extend(np.clip(q,lower,upper))
        return np.asarray(targets,dtype=np.float32)

    def update_imu(self,gyro,specific_force,gravity_body,dt,stationary):
        gyro=np.asarray(gyro)
        angular_acc=(gyro-self.previous_gyro)/dt if self.imu_initialized else np.zeros(3)
        self.previous_gyro=gyro.copy();self.imu_initialized=True
        # Unitree MJCF IMU offset in base coordinates. Compensate the sensor's
        # rotational acceleration to obtain acceleration of the base origin.
        offset=np.array([-.02557,0.,.04232])
        acceleration=(np.asarray(specific_force)+9.81*np.asarray(gravity_body)
                      -np.cross(angular_acc,offset)-np.cross(gyro,np.cross(gyro,offset)))
        self.velocity_estimate+=dt*(acceleration-np.cross(gyro,self.velocity_estimate))
        # Leaky integration: a pure wz command keeps stationary=False, so without this
        # damping the estimate integrates open-loop and fabricates forward velocity.
        self.velocity_estimate*=(1.-.5*dt)
        if stationary:
            self.velocity_estimate*=.9
