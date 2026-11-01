"""Small deterministic tactical model, NOT a rigid-body/contact simulator."""
from dataclasses import dataclass, replace
from enum import IntEnum
import math
import numpy as np


class Action(IntEnum):
    HOLD = 0
    APPROACH = 1
    LEFT = 2
    RIGHT = 3
    RETREAT = 4
    SEARCH = 5
    DEFEND = 6


@dataclass(frozen=True)
class TacticalConfig:
    teams: int = 4
    bounds: tuple = (0.4, 3.2, 0.4, 3.2)
    radius_m: float = 0.20
    margin_m: float = 0.08
    dt_s: float = 0.5
    speed_mps: float = 0.08
    capture_distance_m: float = 0.24
    max_steps: int = 120
    holding_reward: float = 0.1
    capture_reward: float = 1.0
    win_reward: float = 5.0
    loss_reward: float = -1.0
    elimination_reward: float = -5.0

    def __post_init__(self):
        if type(self.teams) is not int or not 2 <= self.teams <= 4:
            raise ValueError('teams must be 2..4')
        if (len(self.bounds) != 4 or not all(math.isfinite(x) for x in self.bounds)
                or self.bounds[0] >= self.bounds[1] or self.bounds[2] >= self.bounds[3]):
            raise ValueError('invalid inner bounds')
        if type(self.max_steps) is not int or self.max_steps < 1:
            raise ValueError('max_steps must be positive integer')
        for name in ('radius_m','margin_m','dt_s','speed_mps','capture_distance_m'):
            if not math.isfinite(getattr(self,name)) or getattr(self,name) <= 0:
                raise ValueError(f'invalid {name}')
        for name in ('holding_reward','capture_reward','win_reward','loss_reward','elimination_reward'):
            if not math.isfinite(getattr(self,name)):
                raise ValueError(f'invalid {name}')
        if min(self.bounds[1]-self.bounds[0],self.bounds[3]-self.bounds[2]) <= 2*(self.radius_m+self.margin_m):
            raise ValueError('arena too small')


@dataclass(frozen=True)
class TacticalState:
    positions: tuple
    cube_xy: tuple = (1.8, 1.8)
    carrier: int = -1
    alive: tuple = (True, True, True, True)
    step: int = 0


def validate_state(s,c):
    if (len(s.positions)!=c.teams or len(s.alive)!=c.teams
            or any(len(p)!=2 or not all(math.isfinite(v) for v in p) for p in s.positions)
            or len(s.cube_xy)!=2 or not all(math.isfinite(v) for v in s.cube_xy)
            or type(s.carrier) is not int or not -1 <= s.carrier < c.teams
            or any(type(a) is not bool for a in s.alive)
            or type(s.step) is not int or s.step < 0
            or (s.carrier>=0 and not s.alive[s.carrier])):
        raise ValueError('invalid tactical state')


def reset(c):
    x0,x1,y0,y1=c.bounds
    inset=c.radius_m+c.margin_m+0.05
    corners=((x0+inset,y0+inset),(x1-inset,y1-inset),
             (x0+inset,y1-inset),(x1-inset,y0+inset))
    return TacticalState(corners[:c.teams],((x0+x1)/2,(y0+y1)/2),-1,(True,)*c.teams)


def target_for(s,agent,action,c):
    p=np.array(s.positions[agent],dtype=float)
    cube=np.array(s.positions[s.carrier] if s.carrier>=0 else s.cube_xy)
    center=np.array(((c.bounds[0]+c.bounds[1])/2,(c.bounds[2]+c.bounds[3])/2))
    d=cube-p
    if action in (Action.HOLD,Action.SEARCH) or (action==Action.DEFEND and s.carrier!=agent):
        return tuple(p)
    if action in (Action.RETREAT,Action.DEFEND):
        return tuple(center)
    if action==Action.APPROACH:
        return tuple(cube)
    norm=float(np.linalg.norm(d))
    if norm<1e-9:
        return tuple(p)
    tangent=np.array((-d[1],d[0]))/norm
    sign=1 if action==Action.LEFT else -1
    return tuple(p+d/norm*c.radius_m+sign*tangent*(2*c.radius_m+c.margin_m))


def heuristic_action(s,i,c):
    if not s.alive[i]:
        return Action.HOLD
    if s.carrier==i:
        return Action.DEFEND
    return Action.APPROACH


def transition(s,actions,c):
    validate_state(s,c)
    if len(actions)!=c.teams:
        raise ValueError('one action per agent required')
    actions=tuple(Action(a) for a in actions)
    if s.step>=c.max_steps:
        return s,np.zeros(c.teams),True
    old=np.array(s.positions,dtype=float)
    new=old.copy()
    alive=list(s.alive)
    rewards=np.zeros(c.teams)
    for i in range(c.teams):
        if not alive[i]:
            continue
        target=np.array(target_for(s,i,actions[i],c))
        delta=target-old[i]
        length=float(np.linalg.norm(delta))
        if length>0:
            new[i]+=delta/length*min(length,c.speed_mps*c.dt_s)
    # Swept relative segments; conflicting proposals freeze both agents. No push
    # dynamics, theft, inertia, gripper geometry, occlusion or sensing are modeled.
    blocked=set()
    for i in range(c.teams):
        for j in range(i):
            if not (alive[i] and alive[j]):
                continue
            rel=old[i]-old[j]
            delta=(new[i]-old[i])-(new[j]-old[j])
            den=float(delta@delta)
            t=float(np.clip(-(rel@delta)/den,0,1)) if den>0 else 0
            if np.linalg.norm(rel+t*delta)<2*c.radius_m+c.margin_m:
                blocked.update((i,j))
    # Resolve again after freezes, since a moving agent may hit a frozen one.
    while blocked:
        changed=False
        for i in blocked:
            if not np.array_equal(new[i],old[i]):
                new[i]=old[i]
                changed=True
        if not changed:
            break
        for i in range(c.teams):
            for j in range(i):
                if not (alive[i] and alive[j]):
                    continue
                rel=old[i]-old[j]
                delta=(new[i]-old[i])-(new[j]-old[j])
                den=float(delta@delta)
                t=float(np.clip(-(rel@delta)/den,0,1)) if den>0 else 0
                if np.linalg.norm(rel+t*delta)<2*c.radius_m+c.margin_m:
                    blocked.update((i,j))
    x0,x1,y0,y1=c.bounds
    for i,(x,y) in enumerate(new):
        if alive[i] and min(x-x0,x1-x,y-y0,y1-y)<c.radius_m:
            alive[i]=False
            rewards[i]+=c.elimination_reward
    carrier=s.carrier
    cube=s.cube_xy
    if carrier>=0 and not alive[carrier]:
        carrier=-1
        cube=((x0+x1)/2,(y0+y1)/2)
    if carrier<0:
        eligible=[i for i in range(c.teams) if alive[i]
                  and math.dist(new[i],cube)<=c.capture_distance_m]
        # Simultaneous candidates remain unresolved; never award by array order.
        if len(eligible)==1:
            carrier=eligible[0]
            rewards[carrier]+=c.capture_reward
    if carrier>=0:
        cube=tuple(new[carrier])
        rewards[carrier]+=c.holding_reward
    done=s.step+1>=c.max_steps or not any(alive)
    if done and carrier>=0:
        rewards+=np.array([c.win_reward if i==carrier else c.loss_reward if alive[i] else 0.0
                           for i in range(c.teams)])
    out=TacticalState(tuple(map(tuple,new)),tuple(cube),carrier,tuple(alive),s.step+1)
    return out,rewards,done


def local_features(s,i,c):
    """Perfect-state toy features; NOT equivalent to the real perception stack."""
    p=np.array(s.positions[i])
    scale=max(c.bounds[1]-c.bounds[0],c.bounds[3]-c.bounds[2])
    cube=np.array(s.positions[s.carrier] if s.carrier>=0 else s.cube_xy)
    rivals=sorted((np.array(s.positions[j])-p for j in range(c.teams) if j!=i and s.alive[j]),
                  key=lambda d:float(d@d))
    near=rivals[0]/scale if rivals else np.zeros(2)
    x0,x1,y0,y1=c.bounds
    return np.array([1,*(cube-p)/scale,*near,
        (p[0]-x0)/scale,(x1-p[0])/scale,(p[1]-y0)/scale,(y1-p[1])/scale,
        float(s.carrier==i),float(s.carrier>=0 and s.carrier!=i),float(s.alive[i])],dtype=float)


def critic_features(s,i,c):
    # Centralized training information plus agent identity for individual rewards.
    scale=max(c.bounds[1]-c.bounds[0],c.bounds[3]-c.bounds[2])
    return np.concatenate(([1.0],np.array(s.positions).ravel()/scale,
        np.array(s.alive,dtype=float),[float(s.carrier==j) for j in range(c.teams)],
        np.eye(c.teams)[i],[s.step/c.max_steps]))
