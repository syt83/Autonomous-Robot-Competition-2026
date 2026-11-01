"""Upper-level UCT search and guarded BT/Kalman/MPPI composition, ROS-free."""
from dataclasses import dataclass, field
import math
import numpy as np
from robot_navigation.mission2_tactical_sim import (
    Action, TacticalConfig, TacticalState, heuristic_action, target_for, transition, validate_state,
)
from robot_navigation.mission2_bt_experiment import Decision, _relative_opponents
from robot_navigation.mission2_review_experiment import Mission2ReviewExperiment, ReviewConfig


@dataclass(frozen=True)
class SearchConfig:
    iterations: int = 48
    depth: int = 8
    exploration: float = 1.4
    discount: float = 0.98
    seed: int = 42

    def __post_init__(self):
        if type(self.iterations) is not int or self.iterations<1 or type(self.depth) is not int or self.depth<1:
            raise ValueError('positive integer iterations/depth required')
        if not math.isfinite(self.exploration) or self.exploration<0 or not 0<self.discount<=1:
            raise ValueError('invalid exploration/discount')


@dataclass
class _Node:
    state: TacticalState
    visits: int = 0
    total: float = 0.0
    children: dict = field(default_factory=dict)
    rewards: dict = field(default_factory=dict)


@dataclass(frozen=True)
class SearchResult:
    action: Action
    visits: tuple
    values: tuple


class TacticalMCTS:
    """UCT for one agent against explicit heuristic opponents, not minimax.

    Search models only kinematics; it must never bypass real safety guards.
    """
    def __init__(self, simulation=None, search=None):
        self.simulation=simulation or TacticalConfig()
        self.cfg=search or SearchConfig()
        self.rng=np.random.default_rng(self.cfg.seed)

    def _advance(self,state,agent,action):
        actions=[heuristic_action(state,i,self.simulation) for i in range(self.simulation.teams)]
        actions[agent]=action
        return transition(state,actions,self.simulation)

    def choose(self,state,agent=0):
        c=self.simulation
        validate_state(state,c)
        if type(agent) is not int or not 0<=agent<c.teams:
            raise ValueError('invalid agent')
        if not state.alive[agent] or state.step>=c.max_steps:
            return SearchResult(Action.HOLD,(0,)*len(Action),(0.0,)*len(Action))
        root=_Node(state)
        for _ in range(self.cfg.iterations):
            node=root
            path=[root]
            rewards=[]
            depth=0
            done=False
            while depth<self.cfg.depth:
                missing=[a for a in Action if a not in node.children]
                if missing:
                    action=missing[int(self.rng.integers(len(missing)))]
                    nxt,r,done=self._advance(node.state,agent,action)
                    child=_Node(nxt)
                    node.children[action]=child
                    node.rewards[action]=float(r[agent])
                    rewards.append(float(r[agent]))
                    node=child
                    path.append(node)
                    depth+=1
                    break
                action=max(node.children,key=lambda a:
                    node.children[a].total/max(1,node.children[a].visits)
                    +self.cfg.exploration*math.sqrt(math.log(max(1,node.visits))/max(1,node.children[a].visits)))
                rewards.append(node.rewards[action])
                node=node.children[action]
                path.append(node)
                depth+=1
                if node.state.step>=c.max_steps or not any(node.state.alive):
                    done=True
                    break
            rollout=node.state
            future=0.0
            discount=1.0
            while depth<self.cfg.depth and not done:
                actions=[heuristic_action(rollout,i,c) for i in range(c.teams)]
                if self.rng.random()<0.25:
                    actions[agent]=Action(int(self.rng.integers(len(Action))))
                rollout,r,done=transition(rollout,actions,c)
                future+=discount*float(r[agent])
                discount*=self.cfg.discount
                depth+=1
            # Nonterminal shaping applies only to search, never as claimed win probability.
            if not done and rollout.alive[agent] and rollout.carrier!=agent:
                future-=discount*math.dist(rollout.positions[agent],rollout.cube_xy)
            # Each child stores return from its incoming action, so UCT compares
            # action values including immediate reward without double-counting.
            for index in range(len(rewards)-1,-1,-1):
                future=rewards[index]+self.cfg.discount*future
                child=path[index+1]
                child.visits+=1
                child.total+=future
            root.visits+=1
            root.total+=future
        visits=tuple(root.children[a].visits if a in root.children else 0 for a in Action)
        values=tuple(root.children[a].total/max(1,root.children[a].visits) if a in root.children else 0 for a in Action)
        chosen=max(root.children,key=lambda a:(root.children[a].visits,values[int(a)]))
        return SearchResult(chosen,visits,values)


class Mission2MCTSExperiment:
    """Optional upper strategy for the previous guarded review experiment.

    Requires ALL configured rivals to be observed, plus a fresh cube observation.
    Missing rivals fall back to BT; no invisible opponent is invented as absent.
    """
    def __init__(self, review=None, search=None):
        self.guard=Mission2ReviewExperiment(review or ReviewConfig())
        self.search_cfg=search or SearchConfig()
        self.last_search=None

    def step(self,data):
        try:
            return self._step(data)
        except (ValueError, ArithmeticError):
            self.last_search=None
            return Decision('MCTS_ERROR_STOP',0,0,'MCTS','invalid search/model input','UNKNOWN')

    def _step(self,data):
        baseline=self.guard.step(data)
        self.last_search=None
        if baseline.action!='CUBE_APPROACH':
            return baseline
        o=data.observation
        c=self.guard.cfg
        tracks=baseline.tracked_opponents
        if len(tracks)!=c.teams-1:
            return baseline
        pose=o.robot_pose_world
        if o.cube_range_m is None or o.cube_bearing_rad is None:
            return baseline
        angle=pose[2]+o.cube_bearing_rad
        cube=(pose[0]+o.cube_range_m*math.cos(angle),pose[1]+o.cube_range_m*math.sin(angle))
        carriers=[i+1 for i,t in enumerate(tracks) if t.has_cube is True]
        if carriers:
            return baseline
        sim=TacticalConfig(teams=c.teams,bounds=data.inner_bounds,
            radius_m=c.robot_radius_m,margin_m=c.boundary_margin_m,speed_mps=c.max_speed_mps)
        state=TacticalState((pose[:2],)+tuple((t.x_m,t.y_m) for t in tracks),cube,-1,(True,)*c.teams)
        result=TacticalMCTS(sim,self.search_cfg).choose(state)
        self.last_search=result
        if result.action in (Action.HOLD,Action.SEARCH,Action.DEFEND):
            return Decision('MCTS_HOLD',0,0,'MCTS','tactical search requested hold',baseline.ownership,tracks)
        target=target_for(state,0,result.action,sim)
        dx,dy=target[0]-pose[0],target[1]-pose[1]
        local=(dx*math.cos(pose[2])+dy*math.sin(pose[2]),-dx*math.sin(pose[2])+dy*math.cos(pose[2]))
        x0,x1,y0,y1=data.inner_bounds
        distances=(pose[0]-x0,x1-pose[0],pose[1]-y0,y1-pose[1])
        side=min(range(4),key=lambda i:distances[i])
        distance=distances[side]
        bearing=(math.pi,0,-math.pi/2,math.pi/2)[side]-pose[2]
        if (o.boundary_valid and math.isfinite(o.boundary_age_s)
                and 0<=o.boundary_age_s<=c.bounds_max_age_s
                and o.boundary_distance_m is not None and o.boundary_bearing_rad is not None
                and o.boundary_distance_m<distance):
            distance,bearing=o.boundary_distance_m,o.boundary_bearing_rad
        plan=self.guard.core.mppi.choose(local,c.max_speed_mps,o.clearances_m,distance,bearing,
                                        _relative_opponents(tracks,pose))
        if plan is None:
            return Decision('MCTS_BLOCKED',0,0,'MCTS','no safe MPPI rollout',baseline.ownership,tracks)
        proposal=Decision('MCTS_'+result.action.name,plan.linear_mps,plan.angular_rps,
                          'MCTS','upper strategy with final command validation',baseline.ownership,tracks,plan.cost)
        if not self.guard.validate_command(o,proposal,data.inner_bounds):
            return Decision('MCTS_REJECTED',0,0,'MCTS','final command rejected',baseline.ownership,tracks)
        return proposal
