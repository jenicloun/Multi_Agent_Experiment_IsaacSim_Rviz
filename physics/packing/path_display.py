"""현재 주행이 승인된 로봇의 예측 경로만 표시한다."""
class RouteLayer:
    """A booking and an active trip are separate. Never expose the ready-state preview."""
    def __init__(self):
        self.shown=[[],[]]
        self.trip=[None,None]
    def update(self,s,i,leg,command,parked):
        if not leg or leg.get("end_s") is not None or s.phase!="ACTIVE":
            return self.remove(s,i)
        active=self.trip[i] is leg
        if not s.core.plan or not s.core.history: return
        # The caller verifies the actual wheel sign, current command and every CBS gate.
        if not active and (not any(command) or parked or i in s.m.holds): return
        grant=s.core.history[-1]
        if grant["epoch"]!=s.core.epoch or not grant["itinerary"][i]: return
        if grant["itinerary"][i][-1]!=leg["dock"]: return
        route=[list(v) for v in grant["display_paths"][i]]
        if len(route)<2: return
        if active and self.shown[i]==route: return
        # vertices_join in the saved planner supplies the prefix and the changed suffix.
        self.shown[i]=route
        self.trip[i]=leg
        self.emit(s,i,"revise" if active else "show",command,leg)
    def remove(self,s,i):
        if self.trip[i] is None: return
        old=self.trip[i]
        self.shown[i]=[]
        self.trip[i]=None
        self.emit(s,i,"clear",(0.,0.),old)
