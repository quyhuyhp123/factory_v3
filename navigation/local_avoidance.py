"""Reactive local avoidance (sampling, DWA-style) under the global planner.

Follows docs/perception/dynamic_avoidance.md: the path follower proposes a
command [vx, vy, yaw_rate]; if its short trajectory (horizon + braking sweep)
would come too close to anything, lower speeds and sideways offsets are tried
and the safe one that makes the most progress along the path is used. When
the nominal command is safe again it is preferred. Nothing safe -> yield in
place (zero translation). The Safety Supervisor still has the final word.

The clearance callback sees time, so moving people are checked where they
will be (tracked velocity), not only where they are now - this is what the
global re-planner (~1 Hz, static view) cannot do.
"""
import math


class LocalAvoidance:
    def __init__(self,config):
        self.config=config

    def rollout(self,pose,cmd,stop_distance):
        """World points (t, x, y) of the command over the horizon, then the braking sweep."""
        # Straight line in the commanded direction (the yaw rate only re-aims the
        # body), exactly like the Safety Supervisor's own prediction: a long
        # curved arc at speed would 'hit' the walls of a 1.66 m corridor while the
        # path follower keeps correcting. Horizon shrinks with speed (<= 1.5 m).
        c=self.config; x,y,yaw=pose; vx,vy,_=cmd
        speed=math.hypot(vx,vy)
        horizon=min(c['horizon_s'],c.get('horizon_m',1.5)/speed) if speed>1e-6 else c['horizon_s']
        out=[]; t=0.; step=c['step_s']
        wx,wy=math.cos(yaw)*vx-math.sin(yaw)*vy,math.sin(yaw)*vx+math.cos(yaw)*vy
        while t<horizon-1e-9:
            t=min(horizon,t+step); out.append((t,x+wx*t,y+wy*t))
        x,y=x+wx*horizon,y+wy*horizon
        if speed>1e-6:
            h=yaw; d=stop_distance(speed)
            dx,dy=(math.cos(h)*vx-math.sin(h)*vy)/speed,(math.sin(h)*vx+math.cos(h)*vy)/speed
            n=max(1,math.ceil(d/.1))
            out+=[(t,x+dx*d*k/n,y+dy*d*k/n) for k in range(1,n+1)]
        return out

    def clearance(self,pose,cmd,clear,stop_distance):
        return min((clear((px,py),t) for t,px,py in self.rollout(pose,cmd,stop_distance)),default=math.inf)

    def candidates(self,nominal):
        vx,vy,wz=nominal; c=self.config; out=[]
        for s in c['speed_scales']:
            out.append((vx*s,vy*s,wz))
        # Absolute creep speed: at 1 m/s even 30 % still brakes for ~0.5 m, which
        # would park the robot well short of where the behaviour layer stops it.
        speed=math.hypot(vx,vy); creep=c.get('creep_m_s',.15)
        if speed>creep: out.append((vx*creep/speed,vy*creep/speed,wz))
        for lat in c['lateral_m_s']:
            for sign in (1,-1):
                for s in c['lateral_speed_scales']:
                    out.append((vx*s,vy*s+sign*lat,wz*.5))
        return out

    def evade(self,pose,clear,stop_distance):
        """A moving obstacle will reach the robot's spot: the sidestep / back-off
        that keeps the most room (static map included). None if standing still
        stays clear or nothing improves on it."""
        stay=min(clear(pose[:2],t) for t in [k*self.config['step_s'] for k in range(int(self.config['horizon_s']/self.config['step_s'])+1)])
        if stay>=self.config['min_clearance_m']: return None
        best=None
        for cmd in [(0.,.22,0.),(0.,-.22,0.),(0.,.12,0.),(0.,-.12,0.),(-.15,0.,0.),(-.12,.15,0.),(-.12,-.15,0.),(.15,.18,0.),(.15,-.18,0.)]:
            cl=self.clearance(pose,cmd,clear,lambda s:0.)
            if best is None or cl>best[1]: best=(cmd,cl)
        return list(best[0]) if best and best[1]>stay+.05 else None

    def choose(self,pose,nominal,target,clear,stop_distance):
        """Returns (command, mode, clearance): mode NOMINAL | AVOID | YIELD."""
        margin=self.config['min_clearance_m']
        if math.hypot(nominal[0],nominal[1])<1e-6: return list(nominal),'NOMINAL',math.inf
        c0=self.clearance(pose,nominal,clear,stop_distance)
        if c0>=margin: return list(nominal),'NOMINAL',c0
        start=math.dist(pose[:2],target); best=None
        for cmd in self.candidates(nominal):
            if math.hypot(cmd[0],cmd[1])<1e-6: continue
            cl=self.clearance(pose,cmd,clear,stop_distance)
            if cl<margin: continue
            end=self.rollout(pose,cmd,lambda s:0.)[-1]
            progress=start-math.dist(end[1:],target)
            if progress<=self.config['min_progress_m']: continue
            score=progress+self.config['clearance_weight']*min(cl,1.)
            if best is None or score>best[0]: best=(score,cmd,cl)
        if best: return list(best[1]),'AVOID',best[2]
        # Turning in place is fine if the spot itself stays clear.
        return [0.,0.,nominal[2] if clear(pose[:2],0.)>=margin else 0.],'YIELD',c0
