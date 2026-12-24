"""예약 구간 안에서 스키드 주행 차체의 회전과 직진을 순서대로 추종한다."""
import math


def wrap(angle):
    return math.remainder(angle,2*math.pi)


def limit(x,bound):
    return max(-bound,min(bound,x))


class Follower:
    def __init__(self):
        self.key=None

    def vertex_command(self,p,goal,gear,limits,braking,heading_budget,turn_error):
        """Closed-loop drive along one granted straight or one stationary turn.

        The next straight's bearing is deliberately unavailable until the
        current vertex and the measured brake have both been acknowledged.
        """
        linear,angular=limits
        if not gear:
            # turn_error retains the authorized sign even very close to pi.
            if abs(turn_error)<=.006:return (0.,0.)
            return (0.,limit(2.1*turn_error,angular))
        c,s=math.cos(goal[2]),math.sin(goal[2])
        dx,dy=goal[0]-p[0],goal[1]-p[1]
        remaining=gear*(dx*c+dy*s)
        if remaining<=.0018:return (0.,0.)
        # Reserve both controller latency and the physical stopping distance.
        latency=2./15.
        speed=min(linear,2.*remaining,
                  2*remaining/(latency+math.sqrt(latency**2+2*remaining/braking)))
        lateral=gear*(-s*dx+c*dy)
        steer=limit(math.atan2(lateral,.22),min(.046,heading_budget))
        steer*=min(1.,remaining/.09)
        heading=wrap(goal[2]-p[2])+steer
        correction=limit(2.8*heading,min(.095,angular))
        return (gear*speed,correction)

    def command(self,key,a,b,p,limits,tol,yaw_tol,pivot,packing=False,through=False,terminal=False,turn_sign=0,skid_dock=False,turn_anchor=None,turn_tracking=0.,bearing_limit=.60):
        dx,dy=b[0]-p[0],b[1]-p[1]
        dist=math.hypot(dx,dy)
        length=math.dist(a[:2],b[:2])
        vmax,wmax=limits
        if turn_sign:
            if self.key!=key:
                self.key,self.phase=key,"center"
            hx,hy=math.cos(p[2]),math.sin(p[2])
            ax,ay=turn_anchor or a[:2]
            ux,uy=ax-p[0],ay-p[1]
            forward=ux*hx+uy*hy
            if self.phase=="center":
                error=wrap(a[2]-p[2])
                if abs(forward-pivot)>.010 or abs(error)>.035:
                    return (limit(1.7*(forward-pivot),.12),limit(3*error,.30)),False,"TURNING"
                self.phase="rotate"
                self.turn_sample=tuple(p)
                self.measured_pivot=pivot
            yaw_error=wrap(b[2]-p[2])
            if self.phase=="rotate":
                if abs(yaw_error)>.025:
                    if abs(yaw_error)>math.pi-.18: yaw_error=turn_sign*abs(yaw_error)
                    # Physical skid axle feedback in the base frame. Reject
                    # a turn that can no longer fit the reserved tracking tube.
                    lateral=-ux*hy+uy*hx
                    drift=max(abs(ux-pivot*hx),abs(uy-pivot*hy))
                    if drift>turn_tracking:
                        return (0.,0.),False,"TURN_TUBE_EXIT"
                    omega=limit(2.6*yaw_error,min(.32 if turn_anchor else .55,wmax))
                    # Estimate the instantaneous skid axle over a finite odometry arc.
                    # A pivot behind the nominal one requires a shorter forward
                    # radius; wheel slip cannot be corrected by yaw feedback alone.
                    last=self.turn_sample
                    sweep=wrap(p[2]-last[2])
                    if abs(sweep)>=.16:
                        mid=last[2]+sweep/2
                        transverse=-(p[0]-last[0])*math.sin(mid)+(p[1]-last[1])*math.cos(mid)
                        measured=-transverse/(2*math.sin(sweep/2))
                        self.measured_pivot=.6*self.measured_pivot+.4*(pivot+limit(measured-pivot,turn_tracking))
                        self.turn_sample=tuple(p)
                    radial=pivot+limit(self.measured_pivot-pivot+turn_sign*lateral,.72*turn_tracking)
                    if drift>.025 and abs(forward-radial)>abs(lateral)+.008:
                        return (limit(2.8*(forward-radial),.08),0.),False,"TURN_CENTERING"
                    if drift>.022:
                        omega=limit(omega,.24)
                    speed=omega*lateral+2.8*(forward-radial)
                    return (limit(speed,.12),omega),False,"TURNING"
                self.phase="settle"
            done=dist<tol and abs(yaw_error)<yaw_tol
            forward=dx*hx+dy*hy
            if done: return (0.,0.),True,"WAITING"
            # Axle recentering after rotation is an axial translation. Use
            # its remaining distance to reduce lateral error before docking.
            ex=dx+pivot*(math.cos(b[2])-hx)
            ey=dy+pivot*(math.sin(b[2])-hy)
            along=ex*math.cos(b[2])+ey*math.sin(b[2])
            cross=-ex*math.sin(b[2])+ey*math.cos(b[2])
            steer=limit(math.atan2(cross,max(.075,abs(along))),.22) if along>.025 else 0.
            heading=wrap(b[2]+steer-p[2])
            speed=limit(1.5*forward,.12)*max(.15,1.-abs(heading)/.32)
            return (speed,limit(2.7*heading,.30)),False,"TURNING"
        if packing:
            from dock_curve import curved,follow
            if curved(a,b):
                if self.key!=key:
                    drive=follow(a,b,p,vmax,wmax,pivot)
                    if drive is not None: return drive,False,"DOCK_CLEARANCE_CURVE"
                    # Finish against the terminal axle pose. Lock this phase so a
                    # centimetre of overshoot never requests a 180-degree reversal.
                    self.key=key
                    self.phase="dock_align"
                    self.travel=b[2]
                    self.initial=p[2]
                    self.reverse=False
            if length>.025 and abs(wrap(b[2]-a[2]))<.01 and (
                    (b[0]-a[0])*math.cos(a[2])+(b[1]-a[1])*math.sin(a[2])<-.02):
                along=-(dx*math.cos(b[2])+dy*math.sin(b[2]))
                cross=-dx*math.sin(b[2])+dy*math.cos(b[2])
                error=wrap(b[2]-p[2])
                if dist<tol and abs(error)<yaw_tol: return (0.,0.),True,"WAITING"
                steer=limit(math.atan2(cross,max(.09,along)),.40) if along>tol else 0.
                speed=-min(vmax,.12,max(0.,1.5*along))*max(0.,1-(abs(error)/.6)**2)
                return (speed,limit(3*(error-steer),wmax)),False,"DOCK_RETREAT"
        if key!=self.key:
            self.key=key
            # A short off-grid recovery chord already fits inside the reserved
            # tracking margin. Remove its longitudinal error at the target heading.
            self.phase="translate" if length>(.075 if packing else .21) else "settle"
            self.travel=math.atan2(b[1]-a[1],b[0]-a[0]) if length>tol else p[2]
            self.reverse=abs(wrap(self.travel-(a[2] if packing else p[2])))>math.pi/2
            if self.phase=="settle" and abs(wrap(b[2]-p[2]))>.35:
                self.phase="center"
            self.initial=p[2]
            if packing and terminal and length<.001 and dist>tol and abs(wrap(b[2]-p[2]))<.30:
                self.travel=b[2]
                self.reverse=False
                self.phase="translate"
        forward=dx*math.cos(p[2])+dy*math.sin(p[2])
        yaw_error=wrap(b[2]-p[2])
        if self.phase in ("translate","setback") and packing:
            # Steer the axle point. Steering a point behind a skid pivot from its
            # instantaneous cross-track error initially moves that point the other way.
            ex=dx+pivot*(math.cos(b[2])-math.cos(p[2]))
            ey=dy+pivot*(math.sin(b[2])-math.sin(p[2]))
            along=ex*math.cos(self.travel)+ey*math.sin(self.travel)
            lateral=-ex*math.sin(self.travel)+ey*math.cos(self.travel)
            if through and along<tol and abs(lateral)<.14:
                return (0.,0.),True,"MOVING"
            advance=-1. if self.reverse else 1.
            remaining=.008 if skid_dock else .035
            if not through and along<remaining and abs(lateral)>max(.014,tol) and self.phase!="setback":
                self.phase="setback"
            if self.phase=="setback":
                if along<.115:
                    # Steer the axle toward the rear of its already reserved
                    # correction corridor. Backing along the final heading alone
                    # repeatedly amplifies cross-track error on a short skid leg.
                    offset=limit(math.atan2(lateral,max(.06,.13-along)),.55)
                    heading=self.travel+(math.pi if self.reverse else 0.)-offset
                    error=wrap(heading-p[2])
                    speed=min(.09,max(.025,1.4*(.13-along)))*max(0.,1-(abs(error)/.65)**2)
                    return (-advance*speed,limit(3.*error,wmax)),False,"MOVING"
                self.phase="translate"
            if not through and math.hypot(ex,ey)<tol*.72:
                self.phase="dock_align"
            else:
                bearing=self.travel+limit(math.atan2(lateral,.20 if through else max(.06,abs(along))),bearing_limit)
                err=wrap(bearing+(math.pi if self.reverse else 0)-p[2])
                speed=advance*limit(1.6*along,vmax)*max(0.,1-(abs(err)/.65)**2)
                if skid_dock and not through and along<.30:
                    # The loaded skid base turns more slowly than the chassis
                    # translates. Close heading error before using up the final
                    # straight-line approach; both tolerances remain unchanged.
                    speed=limit(speed,max(.012,.10/(1.+18.*abs(err))))
                return (speed,limit(2.8*err,wmax)),False,"MOVING"
        if self.phase=="dock_align":
            if dist<tol and abs(yaw_error)<yaw_tol:
                return (0.,0.),True,"WAITING"
            if abs(yaw_error)<yaw_tol and dist>tol:
                self.phase="translate"
            axle_forward=forward+pivot*(math.cos(yaw_error)-1)
            return (limit(1.4*axle_forward,vmax),limit(3.*yaw_error,min(wmax,.25))),False,"MOVING"
        if self.phase=="translate":
            along=dx*math.cos(self.travel)+dy*math.sin(self.travel)
            lateral=-dx*math.sin(self.travel)+dy*math.cos(self.travel)
            if dist<tol or (abs(along)<.045 and abs(lateral)<.13):
                self.phase="center" if abs(yaw_error)>.35 else "settle"
                self.initial=p[2]
            else:
                bearing=self.travel+limit(math.atan2(lateral,max(.42,along)),.58)
                err=wrap(bearing+(math.pi if self.reverse else 0)-p[2])
                alignment=max(0.,1.-(abs(err)/.47)**2)
                v=limit(1.6*along,vmax)*(-1 if self.reverse else 1)*alignment
                return (v,limit(3.2*err,wmax)),False,"MOVING"
        # The measured skid pivot is ahead of base_link. Center that point before
        # rotating, then bring base_link back to the waypoint along the new heading.
        if self.phase=="center":
            if abs(forward-pivot)>.028:
                return (limit(1.8*(forward-pivot),vmax),limit(3*wrap(self.initial-p[2]),wmax)),False,"TURNING"
            self.phase="rotate"
        if self.phase=="rotate":
            if abs(yaw_error)>yaw_tol*.8:
                speed=1.6*(forward-pivot)
                omega=limit(4.*yaw_error,wmax)
                return (limit(speed,vmax),omega),False,"TURNING"
            self.phase="settle"
        done=abs(forward)<tol and abs(yaw_error)<yaw_tol
        return ((0.,0.) if done else (limit(1.7*forward,vmax),limit(4.*yaw_error,wmax))),done,"WAITING"
