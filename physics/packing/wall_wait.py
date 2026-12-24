"""Continuous wall-clock inactivity of each unfinished worker, from measured motion."""
import math
import time


class WaitClock:
    def __init__(self, wall, sim):
        self.start = self.previous = wall
        self.sim = sim
        self.closed = []
        self.interval = None
        self.finished = False

    def sample(self, wall, sim, moving, reason, finished=False):
        if self.finished:
            return
        if not moving and wall > self.previous:
            if self.interval is None:
                self.interval = dict(start_wall_s=self.previous-self.start, start_sim_s=self.sim,
                                     reasons={}, wall_s=0.)
            entry = self.interval
            entry["wall_s"] = wall-self.start-entry["start_wall_s"]
            entry["end_sim_s"] = sim
            entry["reason"] = reason
            entry["reasons"][reason] = entry["reasons"].get(reason, 0.) + wall-self.previous
        if (moving or finished) and self.interval is not None:
            self.closed.append(self.interval)
            self.interval = None
        self.previous, self.sim, self.finished = wall, sim, finished

    def report(self):
        spans = self.closed + ([self.interval] if self.interval is not None else [])
        durations = [s["wall_s"] for s in spans]
        return dict(current_s=self.interval["wall_s"] if self.interval else 0.,
                    max_s=max(durations, default=0.), total_s=sum(durations),
                    episodes=len(durations), finished=self.finished,
                    reason=self.interval["reason"] if self.interval else None)


class WorkMonitor:
    def __init__(self, run, actors, sim):
        self.run = run
        self.begin = time.monotonic()
        self.start_epoch = time.time()
        self.clocks = {i: WaitClock(self.begin,sim) for i in actors}
        self.previous = {}
        self.ended = False

    def observe(self, task, packet, terminal=False):
        if self.ended:
            return
        wall = time.monotonic()
        for i, clock in self.clocks.items():
            if clock.finished:
                continue
            agent = list(packet.values())[i]
            rig = task.arms[i][0].rig
            angle = rig.read()
            target = rig.target
            pose = task.poses[i] if i < 2 else (0.,0.,0.)
            command = getattr(task,"last_cmd",((0.,0.),(0.,0.)))[i] if i < 2 else (0.,0.)
            old = self.previous.get(i)
            moved = False
            state = agent["state"]
            waiting = state.startswith("WAIT") or state in {"PLAN_BLOCKED","PLAN_FAILED","READY","COMPUTING_CBS","OBSTACLE_STOP"}
            base_work = i in task.active_legs and not waiting
            arm_work = not waiting and not agent["failure"] and i not in task.active_legs
            if old is not None:
                p, last_angle, last_target, cmd, base_was_working, arm_was_working = old
                if base_was_working:
                    yaw = math.remainder(pose[2]-p[2], 2*math.pi)
                    heading = p[2]+yaw/2
                    along = (pose[0]-p[0])*math.cos(heading)+(pose[1]-p[1])*math.sin(heading)
                    moved = (abs(cmd[0])>.005 and along*math.copysign(1.,cmd[0])>=.004 or abs(cmd[1])>.025 and
                             yaw*math.copysign(1.,cmd[1])>=.012)
                if arm_was_working and not moved:
                    for joint, goal in last_target.items():
                        if joint not in angle or "wheel" in joint:
                            continue
                        threshold = .0015 if "finger" in joint or "gripper" in joint else .008
                        if abs(goal-last_angle[joint])-abs(goal-angle[joint])>=threshold:
                            moved = True
                            break
            reason = agent["wait_until"] or agent["failure"] or (
                agent["follower"] if i in task.active_legs else task.actions[i])
            if wall-clock.previous > .8:
                # A blocking callback left no intermediate physics feedback.
                moved, reason = False, "물리 피드백 표본 중단 · "+str(reason)
            clock.sample(wall, task.now, moved, str(reason), terminal or task.actions[i]=="DONE")
            # Accumulate slow physical progress between samples. Do not accumulate
            # parked drift, or count changes of command, state or plan as motion.
            if old is None or moved or (base_work,arm_work)!=(old[4],old[5]) or waiting:
                self.previous[i] = (pose,angle,dict(target),command,base_work,arm_work)
            else:
                self.previous[i] = (old[0],old[1],dict(target),command,base_work,arm_work)
        if terminal:
            self.ended = True
            from map_release import atomic
            atomic(self.run/"wall_wait.json",dict(self.report(),intervals={
                str(i):v.closed for i,v in self.clocks.items()}))

    def report(self):
        actors={str(i):c.report() for i,c in self.clocks.items()}
        violations=[dict(robot=i,start_sim_s=span["start_sim_s"],wall_s=span["wall_s"],
                         reasons=span["reasons"])
                    for i,c in self.clocks.items() for span in c.closed+([c.interval] if c.interval else [])
                    if span["wall_s"]>5.]
        return dict(clock="time.monotonic", start_epoch_s=self.start_epoch, limit_s=5., agents=actors,
                    violations=violations,within_limit=not violations,complete=self.ended,
                    measured_all_workers=self.ended and set(actors)=={"0","1","2"} and
                    all(a["finished"] for a in actors.values()))
