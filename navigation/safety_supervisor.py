"""Simulation-only monitor, not certified industrial safety. No pose writes."""
import math
from navigation.lane_map import box_distance
from navigation.local_planner import pose


def path_free(grid,path,distance,shift=(0.,0.)):
    """Footprint clear along the first `distance` metres of the polyline `path`,
    each sample displaced by shift x (fraction of distance travelled)."""
    step=grid.resolution/3; travelled=0.; total=max(distance,1e-9)
    for a,b in zip(path,path[1:]):
        seg=math.dist(a,b)
        if seg<1e-9: continue
        n=max(1,math.ceil(seg/step))
        for i in range(n+1):
            s=travelled+seg*i/n
            if s>distance: return True
            f=s/total; q=(a[0]+(b[0]-a[0])*i/n+shift[0]*f,a[1]+(b[1]-a[1])*i/n+shift[1]*f)
            if not grid.map.safe(q): return False
        travelled+=seg
    return True


def trajectory_free(grid,a,b):
    """Exact full-radius footprint along the predicted segment.
    Grid cells are free only if the whole cell is safe (+~6 cm), which suits
    planning but not monitoring a real pose: near a lane edge the robot's own
    cell can be blocked while it is safe, so every motion was rejected and it
    waited forever, and in the 1.66 m corridors the cells leave only +/-10 cm.
    This matches CorridorGrid.segment_free used by the per-leg check."""
    n=max(1,math.ceil(math.dist(a,b)/(grid.resolution/3)))
    return all(grid.map.safe((a[0]+(b[0]-a[0])*i/n,a[1]+(b[1]-a[1])*i/n)) for i in range(n+1))


def person_in_path(position,path,obstacles,radius,lookahead=3.,step=.1,kinds=('human',)):
    """Nearest person whose box the robot footprint would touch while following
    `path` (polyline) from its projection of `position` for `lookahead` metres.
    Returns (obstacle, distance from robot centre to the person's box) or None.
    People beside the path with room to pass are ignored."""
    people=[o for o in obstacles if o.get('kind') in kinds]
    if not people or len(path)<2: return None
    best=None
    for i,(a,b) in enumerate(zip(path,path[1:])):
        dx,dy=b[0]-a[0],b[1]-a[1]; length2=dx*dx+dy*dy
        t=0. if length2<1e-12 else max(0.,min(1.,((position[0]-a[0])*dx+(position[1]-a[1])*dy)/length2))
        q=(a[0]+t*dx,a[1]+t*dy); d=math.dist(position,q)
        if best is None or d<best[0]-1e-9: best=(d,i,q)
    _,i,q=best
    samples=[q]; left=lookahead; current=q
    for b in path[i+1:]:
        length=math.dist(current,b)
        n=max(1,math.ceil(min(length,left)/step))
        for j in range(1,n+1):
            s=min(length,left)*j/n
            samples.append((current[0]+(b[0]-current[0])*s/max(length,1e-9),current[1]+(b[1]-current[1])*s/max(length,1e-9)))
        left-=length; current=b
        if left<=0: break
    hits=[(box_distance(position,o['bounds']),o) for o in people if any(box_distance(s,o['bounds'])<radius for s in samples)]
    if not hits: return None
    gap,o=min(hits,key=lambda h:h[0])
    return o,gap


def obstacle_in_path(position,path,obstacles,radius,lookahead=3.,step=.1):
    """Nearest person OR object the footprint would touch along the path."""
    return person_in_path(position,path,obstacles,radius,lookahead,step,kinds=('human','object'))


def near_path(position,path,obstacles,clearance,lookahead,kinds=('human',)):
    """Obstacles of `kinds` within `clearance` of the next `lookahead` metres of
    path (e.g. people the robot will pass close to). Returns [(obstacle, gap)]."""
    out=[]
    for o in obstacles:
        if o.get('kind') not in kinds: continue
        found=person_in_path(position,path,[dict(o,kind='human')],clearance,lookahead)
        if found: out.append((o,found[1]))
    return out


class SafetySupervisor:
    def __init__(self,config,braking): self.config=config; self.braking=braking
    def stop_distance(self,speed):
        if not self.braking.get('validated'): raise ValueError('Measured braking calibration required')
        return speed*self.config['reaction_latency_seconds']+speed*speed/(2*self.braking['conservative_deceleration_m_s2'])+self.config['stopping_extra_m']
    def vitals(self,state,age):
        """The robot's own state only: feedback fresh and finite, upright, not fallen."""
        values=state['base_position_m']+state['base_orientation_wxyz']+state['base_linear_velocity_world_m_s']+state['base_angular_velocity_world_rad_s']
        if not all(math.isfinite(v) for v in values) or age>self.config['max_obstacle_age_seconds']: return 'FAULT','Missing/stale/nonfinite feedback'
        q=state['base_orientation_wxyz']; norm=math.sqrt(sum(v*v for v in q))
        if abs(norm-1)>.02: return 'FAULT','Invalid orientation'
        up=1-2*(q[1]*q[1]+q[2]*q[2])
        if up<math.cos(math.radians(self.config['max_tilt_deg'])) or state['base_position_m'][2]<.5: return 'FAULT','Robot unstable/fallen'
        return None,''
    def check(self,state,command,grid,obstacles,age,prediction_velocity=None,path=None,envelope_velocity=None):
        """path: optional polyline the robot is following (starting at its
        position). When given, the stopping horizon is swept ALONG it (arcs,
        corners) instead of along a straight line that would cut into the inside
        wall of a curve the robot is not going to take.
        envelope_velocity: stride-averaged velocity for the speed envelope, for a
        gait whose pelvis surges well above its mean speed within each step
        (SONIC: ~1.45 m/s peaks walking 1.0 m/s). Default: instantaneous."""
        status,reason=self.vitals(state,age)
        if status: return status,reason
        x,y,yaw=pose(state); p=(x,y)
        if not grid.map.safe(p):
            # Walls/lanes violated -> FAULT. A person or object inside the footprint
            # (e.g. walking into a stopped robot) is not the robot leaving its area:
            # stop and wait instead of latching a fault.
            static=getattr(grid.map,'safe_static',None)
            if static is not None and grid.map.obstacles and static(p):
                return 'WAITING_FOR_CLEAR_PATH','Person/obstacle inside safety footprint'
            return 'FAULT','Footprint outside lane or in obstacle'
        raw_speed=math.hypot(*(envelope_velocity if envelope_velocity is not None else state['base_linear_velocity_world_m_s'])[:2])
        if raw_speed>self.config['max_actual_speed_m_s']: return 'FAULT','Actual velocity outside validated envelope'
        actual=prediction_velocity if prediction_velocity is not None else state['base_linear_velocity_world_m_s'][:2]
        speed=math.hypot(*actual)
        braking=self.stop_distance(speed)
        world=(math.cos(yaw)*command[0]-math.sin(yaw)*command[1],math.sin(yaw)*command[0]+math.cos(yaw)*command[1])
        travel=actual if speed>.05 else world
        for o in obstacles:
            extra=self.config['human_extra_m'] if o['kind']=='human' else 0
            d=box_distance(p,o['bounds'])-grid.map.radius
            # "Toward" = the next half metre of travel actually closes the gap,
            # not merely a slightly positive dot product while walking past.
            norm=math.hypot(*travel)
            toward=norm>1e-6 and box_distance((p[0]+travel[0]/norm*.5,p[1]+travel[1]/norm*.5),o['bounds'])<box_distance(p,o['bounds'])-.05
            # People: never move toward one inside braking + extra room; moving
            # away or past (or standing still) is allowed so the robot can give way.
            if d<braking+extra and (toward or (o['kind']!='human' and d<.05)):
                return 'WAITING_FOR_CLEAR_PATH','Human near' if o['kind']=='human' else 'Obstacle in braking envelope'
            # Predict moving volumes through the stopping horizon, not just their current centers.
            horizon=self.config['prediction_seconds']
            lo,hi=o['bounds']; vx,vy=o.get('velocity',[0,0])
            swept=[[min(lo[0],lo[0]+vx*horizon),min(lo[1],lo[1]+vy*horizon)],
                   [max(hi[0],hi[0]+vx*horizon),max(hi[1],hi[1]+vy*horizon)]]
            # Include robot travel before braking as well as the obstacle sweep.
            if o.get('dynamic') and box_distance(p,swept)<grid.map.radius+braking+speed*horizon+extra:
                return 'WAITING_FOR_CLEAR_PATH','Predicted crossing obstacle/human'
        # Lane-edge projection. Measured drift that stays within the footprint's
        # step-sway allowance over the horizon is already reserved for; projecting
        # it plus stopping extra toward a wall blocked every in-place turn in the
        # 1.66 m corridors (only +/-16 cm free), so the robot inched stop-go.
        # Commanded motion is always projected; obstacles above use raw velocity.
        sway=grid.map.config['footprint']['step_sway_m']
        drift=speed*self.config['prediction_seconds']<=sway
        horizon=self.config['prediction_seconds']; latency=self.config['reaction_latency_seconds']
        cmd_len=math.hypot(*world)
        for k,velocity in enumerate([world] if drift else [world,actual]):
            length=math.hypot(*velocity)
            u=(world[0]/cmd_len,world[1]/cmd_len) if cmd_len>1e-6 else (math.cos(yaw),math.sin(yaw))
            if k==1 and velocity[0]*u[0]+velocity[1]*u[1]>0:
                # Measured velocity: the part along the commanded direction runs on
                # through the horizon and braking distance; the sideways part (gait
                # sway, a few degrees of heading error) is corrected by the
                # controller, so it is projected over the reaction latency only.
                # Otherwise a robot keeping close to a wall (keep-right lane) is
                # stopped by its own sway. The exact footprint is still checked
                # every cycle above.
                # Without a command (per-cycle monitor) the robot walks where it
                # faces; moving backwards/sideways is projected in full (else branch).
                par=velocity[0]*u[0]+velocity[1]*u[1]
                perp=(velocity[0]-par*u[0],velocity[1]-par*u[1]); ahead=par*horizon+braking
                end=(x+u[0]*ahead+perp[0]*latency,y+u[1]*ahead+perp[1]*latency)
            else:
                end=(x+velocity[0]*horizon,y+velocity[1]*horizon)
                if length>1e-6: end=(end[0]+velocity[0]/length*braking,end[1]+velocity[1]/length*braking)
            if path is not None and len(path)>=2:
                # Same distances, swept along the planned path; the sideways
                # drift (measured velocity) is added proportionally.
                if k==1 and velocity[0]*u[0]+velocity[1]*u[1]>0: dist,shift=par*horizon+braking,(perp[0]*latency,perp[1]*latency)
                else: dist,shift=length*horizon+(braking if length>1e-6 else 0.),(0.,0.)
                if not path_free(grid,path,dist,shift): return 'WAITING_FOR_CLEAR_PATH','Predicted trajectory/footprint blocked'
                continue
            if not trajectory_free(grid,p,end): return 'WAITING_FOR_CLEAR_PATH','Predicted trajectory/footprint blocked'
        return None,''
