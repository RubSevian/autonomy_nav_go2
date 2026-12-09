## @file navigation_progress.py
# @brief Bounded route progress and repeated-attempt history, independent of ROS.
"""Bounded route progress and repeated-attempt history, independent of ROS.

Planner revisions never count as travel. Cached canonical polylines keep their
credit when an identical/cropped route returns. Ambiguous projections fail
closed. Repetition is an operational limit, not proof of unreachability.
"""
import math
from dataclasses import asdict
from navigation_motion import MotionEvidence


## @brief Compute Euclidean separation between the supplied geometric points.
# @param a First metric XY route point.
# @param b Second metric XY route point.
# @return Result of `math.hypot(a[0] - b[0], a[1] - b[1])`.
def distance(a,b):
    return math.hypot(a[0]-b[0],a[1]-b[1])


## @brief Project the supplied point onto the declared geometric route/image representation.
# @param points Ordered metric XY route vertices in the current route frame.
# @param p Metric XY pose projected onto the route polyline.
# @return `best`. Returns None on the no-value branch.
def project(points,p):
    candidates=[];offset=0.
    for i,(a,b) in enumerate(zip(points,points[1:])):
        length=distance(a,b)
        if length<=1e-8:continue
        ux,uy=(b[0]-a[0])/length,(b[1]-a[1])/length
        along=max(0.,min(length,(p[0]-a[0])*ux+(p[1]-a[1])*uy))
        error=distance(p,(a[0]+along*ux,a[1]+along*uy))
        candidates.append((error,offset+along,(ux,uy),i))
        offset+=length
    if not candidates:return None
    candidates.sort(key=lambda c:c[0])
    best=candidates[0]
    # Crossing/self-overlapping routes have multiple plausible arc coordinates.
    if any(abs(c[0]-best[0])<1e-6 and abs(c[1]-best[1])>1e-4 for c in candidates[1:]):
        return None
    return best


## @brief Keep bounded validated-route advancement and repeated-attempt evidence for one goal.
class RouteProgress:
    ## @brief Initialize bounded route and calibrated displacement evidence for one goal episode.
    # @param noise_bound_m Noise bound m in metres in the operation declared coordinate frame.
    # @param window_s Duration in seconds of the displacement-evidence window.
    # @param endpoint_s Duration in seconds of each robust displacement endpoint estimate.
    # @param route_tolerance_m Route tolerance m in metres in the operation declared coordinate
    #   frame.
    # @param repeat_radius_m Repeat radius m in metres in the operation declared coordinate frame.
    # @param repeat_excursion_m Repeat excursion m in metres in the operation declared coordinate
    #   frame.
    # @param repeat_limit Maximum repeated no-progress episodes allowed by the explicit route
    #   contract.
    # @param route_capacity Maximum number of route records retained for this goal.
    # @param history_capacity Maximum number of progress/repetition history entries retained.
    # @details Invokes `self.reset` on the owned/configured resources.
    # @throws ValueError Raised with `'Invalid route limit'`.
    # @throws ValueError Raised with `'Excursion must leave the repeated region'`.
    # @throws ValueError Raised with `'Invalid history limit'`.
    def __init__(self, *, noise_bound_m=None, window_s=1., endpoint_s=.15,
                 route_tolerance_m=.08, repeat_radius_m=.20,
                 repeat_excursion_m=.6, repeat_limit=3, route_capacity=32,
                 history_capacity=256):
        for v in (route_tolerance_m,repeat_radius_m,repeat_excursion_m):
            if type(v) not in (int,float) or not math.isfinite(v) or v<=0:raise ValueError('Invalid route limit')
        if repeat_excursion_m<=2*repeat_radius_m:raise ValueError('Excursion must leave the repeated region')
        for v in (repeat_limit,route_capacity,history_capacity):
            if type(v) is not int or v<2:raise ValueError('Invalid history limit')
        self.motion=MotionEvidence(noise_bound_m=noise_bound_m,window_s=window_s,endpoint_s=endpoint_s)
        self.route_tolerance=route_tolerance_m
        self.repeat_radius,self.excursion=repeat_radius_m,repeat_excursion_m
        self.repeat_limit,self.route_capacity,self.history_capacity=repeat_limit,route_capacity,history_capacity
        self.reset()

    ## @brief Clear validated routes, motion evidence and bounded repeat history.
    # @details Updates stored `routes`, `route`, `route_stamp`, `reason`, `failure`,
    #   `last_position`.
    # @details Invokes `self.motion.reset` on the owned/configured resources.
    def reset(self):
        self.routes=[];self.route=None;self.route_stamp=0
        self.motion.reset();self.reason='NO_ROUTE';self.failure=None
        self.last_position=None;self.last_stamp=0;self.last_route_sample=None
        self.last_allowed=False;self.travel=0.;self.stop_travel=0.
        self.checkpoints=[];self.credit_count=0;self.repeat_count=0
        self.waiting=False;self.last_stop=None;self.route_s=None

    ## @brief Discard route validity and retain the explicit rejection reason.
    # @param reason Explicit status/rejection reason retained in diagnostics.
    # @details Updates stored `route`, `route_stamp`, `last_route_sample`, `reason`.
    # @details Invokes `self.motion.reset` on the owned/configured resources.
    def invalidate_route(self,reason='NO_ROUTE'):
        self.route=None;self.route_stamp=0;self.last_route_sample=None
        self.motion.reset();self.reason=reason

    ## @brief Check whether two route records preserve the same geometric continuation.
    # @param old Previously admitted metric XY route vertices.
    # @param new New metric XY route vertices compared with the previous route's coverage and
    #   endpoint.
    # @return True if qualification succeeds; False if an explicit rejection branch is reached.
    def _compatible(self,old,new):
        # Every new vertex AND segment midpoint must lie on the stored route
        # in forward order. This prevents a shortcut from matching a detour.
        if distance(old[-1],new[-1])>self.route_tolerance:return False
        probes=[]
        for a,b in zip(new,new[1:]):probes.extend((a,((a[0]+b[0])/2,(a[1]+b[1])/2)))
        probes.append(new[-1]);last=-math.inf
        for p in probes:
            q=project(old,p)
            if q is None or q[0]>self.route_tolerance or q[1]<last-1e-6:return False
            last=q[1]
        return True

    ## @brief Validate and retain one bounded route revision with its source timestamp.
    # @param points Ordered finite metric XY route vertices, bounded to 2 through 256 points.
    # @param stamp Original source timestamp or fixture stamp in the same units as its paired
    #   samples.
    # @return True if qualification succeeds; False if an explicit rejection branch is reached.
    # @details Updates stored `failure`, `last_route_sample`, `last_allowed`, `route`,
    #   `route_stamp`, `reason`.
    # @details Invokes `self.motion.reset` on the owned/configured resources.
    # @throws ValueError Raised with the explicit error branch.
    def set_route(self,points,stamp):
        if type(stamp) is not int or stamp<=self.route_stamp:return False
        try:
            if not 2<=len(points)<=256:raise ValueError()
            route=tuple(tuple(float(v) for v in p) for p in points)
            if any(len(p)!=2 or not all(math.isfinite(v) for v in p) for p in route):raise ValueError()
            if sum(distance(a,b) for a,b in zip(route,route[1:]))<=1e-6:raise ValueError()
        except (ValueError,TypeError,OverflowError):
            self.invalidate_route('INVALID_ROUTE');return False
        index=next((i for i,r in enumerate(self.routes) if self._compatible(r['points'],route)),None)
        if index is None:
            if len(self.routes)>=self.route_capacity:
                self.failure='PROGRESS_HISTORY_EXHAUSTED';return False
            index=len(self.routes);self.routes.append(dict(points=route,credit=None))
        if index!=self.route:
            self.motion.reset();self.last_route_sample=None;self.last_allowed=False
        self.route=index;self.route_stamp=stamp
        self.reason='ROUTE_AVAILABLE'
        return True

    ## @brief Record a bounded route/motion checkpoint for repeated-attempt detection.
    # @param p Metric XY position of the progress/repetition checkpoint.
    # @param tangent Route tangent direction used to qualify repeated checkpoints along the same
    #   route direction.
    # @param kind Explicit checkpoint category used to compare only like repetition events.
    # @details Updates stored `repeat_count`, `failure`.
    def _checkpoint(self,p,tangent,kind):
        if self.route is None:return
        for entry in self.checkpoints:
            if (entry['route']==self.route and entry['kind']==kind and
                    distance(entry['p'],p)<=self.repeat_radius and
                    sum(a*b for a,b in zip(entry['direction'],tangent))>=.8):
                if entry['credit']!=self.credit_count:
                    entry['count']=1;entry['credit']=self.credit_count
                else:entry['count']+=1
                self.repeat_count=entry['count']
                if entry['count']>=self.repeat_limit:self.failure='REPEATED_ATTEMPT'
                return
        if len(self.checkpoints)>=self.history_capacity:
            self.failure='PROGRESS_HISTORY_EXHAUSTED';return
        self.checkpoints.append(dict(route=self.route,kind=kind,p=p,direction=tangent,
                                     credit=self.credit_count,count=1))

    ## @brief Evaluate fresh directed movement against current route progress and repeat history.
    # @param x X coordinate in the function declared geometric frame.
    # @param y Y coordinate in the function declared geometric frame.
    # @param stamp Original source timestamp or fixture stamp in the same units as its paired
    #   samples.
    # @param age Original source-sample age used by this qualification window.
    # @param allowed Whether current fresh authority permits qualification of this sample.
    # @param direction Optional commanded XY motion direction used to reject measured progress
    #   against commanded travel.
    # @return Depending on the accepted/rejected branch: `False`, `credit`.
    # @details Updates stored `reason`, `last_position`, `last_route_sample`, `last_allowed`,
    #   `travel`, `stop_travel`.
    # @details Invokes `self.motion.reset` on the owned/configured resources.
    def observe(self,x,y,stamp,age,allowed,direction=None):
        p=(x,y)
        result=self.motion.observe(x,y,stamp,age)
        self.reason=result.reason
        if result.reason in ('INVALID_SAMPLE','STALE_SAMPLE','TIME_OR_POSE_REVISION','POSE_JUMP','HISTORY_CAPACITY'):
            self.last_position=None;self.last_route_sample=None;self.last_allowed=False
            self.travel=0.;self.stop_travel=0.
            return False
        if result.reason=='DUPLICATE_SAMPLE':return False
        if self.route is None:
            self.reason='NO_ROUTE';return False
        r=self.routes[self.route];q=project(r['points'],p)
        if q is None or q[0]>self.route_tolerance:
            self.reason='OFF_ROUTE_OR_AMBIGUOUS';self.last_route_sample=None
            self.motion.reset();self.last_allowed=False;return False
        _,s,tangent,_=q;self.route_s=s
        if direction is not None and sum(a*b for a,b in zip(direction,tangent))<=0:
            allowed=False
        previous=self.last_route_sample
        self.last_route_sample=(stamp,s)
        if not allowed:
            self.motion.reset('MOTION_NOT_AUTHORIZED');self.reason='MOTION_NOT_AUTHORIZED'
            self.last_allowed=False;self.last_position=None
            # Motion observed while paused cannot earn credit on resumption.
            r['credit']=s if r['credit'] is None else max(r['credit'],s)
            return False
        if not self.last_allowed or previous is None or stamp-previous[0]>250_000_000:
            self.motion.reset();self.motion.observe(x,y,stamp,age)
            r['credit']=s if r['credit'] is None else max(r['credit'],s)
            self.last_allowed=True;self.last_position=p;return False
        if self.last_position is not None and abs(s-previous[1])>2*distance(p,self.last_position)+.02:
            # Nearby arms of a hairpin must not turn millimetres of XY jitter
            # into metres of apparent progress along the route.
            self.reason='ROUTE_COORDINATE_JUMP';self.motion.reset()
            self.last_route_sample=None;self.last_allowed=False;return False
        self.last_allowed=True
        if result.confirmed and self.last_position is not None:
            step=distance(p,self.last_position)
            self.travel+=step;self.stop_travel+=step
        self.last_position=p
        bound=self.motion.noise_bound_m
        credit=(result.confirmed and bound is not None and s-r['credit']>bound and s>previous[1])
        if credit:
            r['credit']=s;self.credit_count+=1;self.reason='NEW_ROUTE_PROGRESS'
        elif result.confirmed:self.reason='NO_NEW_ROUTE_PROGRESS'
        if result.confirmed and self.travel>=self.excursion:
            self._checkpoint(p,tangent,'travel');self.travel=0.
        return credit

    ## @brief Pause displacement credit while preserving accumulated route/repeat evidence.
    # @param waiting Whether motion evidence must be paused while retaining goal history.
    # @details Updates stored `last_stop`, `stop_travel`, `waiting`.
    def stop(self,waiting):
        if waiting and not self.waiting and self.route is not None and self.last_position is not None:
            q=project(self.routes[self.route]['points'],self.last_position)
            if q is not None and (self.last_stop is None or self.stop_travel>=(self.motion.noise_bound_m or math.inf)):
                self._checkpoint(self.last_position,q[2],'stop')
                self.last_stop=self.last_position;self.stop_travel=0.
        self.waiting=waiting

    ## @brief Describe calibrated displacement, route advancement and bounded repeat state.
    # @return Mapping containing `reason`, `failure`, `motion`, `calibrated`, `route_index`,
    #   `route_s_m`, `route_count`, `progress_count`, `repeat_count`, `repeat_limit`,
    #   `history_entries`.
    def snapshot(self):
        return dict(reason=self.reason,failure=self.failure,motion=asdict(self.motion.result),
                    calibrated=self.motion.noise_bound_m is not None,route_index=self.route,
                    route_s_m=self.route_s,route_count=len(self.routes),
                    progress_count=self.credit_count,repeat_count=self.repeat_count,
                    repeat_limit=self.repeat_limit,history_entries=len(self.checkpoints))
