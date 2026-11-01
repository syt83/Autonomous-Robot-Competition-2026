"""Numpy competitive multi-agent PPO with centralized linear value baseline.

MAPPO-style centralized training, decentralized actors; individual competitive
rewards and frozen historical opponents make this a competitive self-play
prototype, not a reproduction of the cooperative MAPPO paper. Offline only.
"""
from dataclasses import dataclass, asdict
import json
from pathlib import Path
import numpy as np
from robot_navigation.mission2_tactical_sim import (
    Action, TacticalConfig, reset, transition, local_features, critic_features,
)


@dataclass(frozen=True)
class PPOConfig:
    episodes: int = 8
    epochs: int = 4
    learning_rate: float = 0.02
    value_learning_rate: float = 0.02
    gamma: float = 0.99
    gae_lambda: float = 0.95
    clip: float = 0.2
    entropy: float = 0.01
    gradient_norm: float = 1.0
    snapshot_interval: int = 2
    pool_size: int = 4
    seed: int = 7

    def __post_init__(self):
        for name in ('episodes','epochs','snapshot_interval','pool_size'):
            if type(getattr(self,name)) is not int or getattr(self,name)<1:
                raise ValueError(f'{name} must be positive integer')
        for name in ('learning_rate','value_learning_rate','gradient_norm'):
            if not np.isfinite(getattr(self,name)) or getattr(self,name)<=0:
                raise ValueError(f'invalid {name}')
        if not 0<self.gamma<=1 or not 0<=self.gae_lambda<=1 or not 0<self.clip<1:
            raise ValueError('invalid PPO discount/clip')
        if not np.isfinite(self.entropy) or self.entropy<0:
            raise ValueError('invalid entropy')


class LinearPolicy:
    def __init__(self, features, rng, weights=None):
        self.weights=(rng.normal(0,0.01,(features,len(Action))) if weights is None
                      else np.array(weights,dtype=float,copy=True))
        if self.weights.shape!=(features,len(Action)) or not np.all(np.isfinite(self.weights)):
            raise ValueError('invalid policy weights')

    def probabilities(self,x):
        x=np.asarray(x,dtype=float)
        if not np.all(np.isfinite(x)):
            raise ValueError('nonfinite actor inputs')
        logits=x@self.weights
        exp=np.exp(logits-np.max(logits,axis=-1,keepdims=True))
        return exp/exp.sum(axis=-1,keepdims=True)

    def copy(self):
        return LinearPolicy(self.weights.shape[0],np.random.default_rng(0),self.weights)


def gae(rewards,values,dones,bootstrap,gamma,lam):
    """Terminal-aware generalized advantage estimation."""
    adv=np.zeros(len(rewards))
    following=float(bootstrap)
    carry=0.0
    for t in range(len(rewards)-1,-1,-1):
        live=1.0-float(dones[t])
        delta=rewards[t]+gamma*following*live-values[t]
        carry=delta+gamma*lam*live*carry
        adv[t]=carry
        following=values[t]
    return adv,adv+np.asarray(values)


def clipped_objective_gradient(weights,x,actions,old_probs,advantages,clip,entropy=0.0):
    """Analytic gradient of PPO clipped surrogate plus policy entropy."""
    logits=x@weights
    exp=np.exp(logits-np.max(logits,axis=1,keepdims=True))
    probs=exp/exp.sum(axis=1,keepdims=True)
    selected=probs[np.arange(len(x)),actions]
    ratios=selected/np.maximum(old_probs,1e-12)
    clipped=np.clip(ratios,1-clip,1+clip)
    terms=np.minimum(ratios*advantages,clipped*advantages)
    active=~(((advantages>=0)&(ratios>1+clip))|((advantages<0)&(ratios<1-clip)))
    onehot=np.eye(len(Action))[actions]
    grad_logits=(active*ratios*advantages)[:,None]*(onehot-probs)
    logp=np.log(np.maximum(probs,1e-12))
    ent=-np.sum(probs*logp,axis=1)
    grad_logits+=entropy*(-probs*(logp+ent[:,None]))
    gradient=x.T@grad_logits/len(x)
    return float(np.mean(terms+entropy*ent)),gradient


def _limit(gradient,limit):
    norm=float(np.linalg.norm(gradient))
    return gradient*min(1.0,limit/max(norm,1e-12))


@dataclass
class TrainingResult:
    policy: LinearPolicy
    critic: np.ndarray
    history: list
    snapshots: tuple


def train(simulation=None,config=None):
    c=simulation or TacticalConfig()
    cfg=config or PPOConfig()
    rng=np.random.default_rng(cfg.seed)
    initial=reset(c)
    policy=LinearPolicy(len(local_features(initial,0,c)),rng)
    critic=np.zeros(len(critic_features(initial,0,c)))
    pool=[policy.copy()]
    history=[]
    for episode in range(cfg.episodes):
        # Rotating the learner seat avoids always learning one corner. The other
        # seats sample frozen historical opponents; only learner trajectories
        # enter the on-policy PPO batch.
        learner=episode%c.teams
        opponents=[pool[int(rng.integers(len(pool)))] for _ in range(c.teams)]
        state=reset(c)
        xs=[]; zs=[]; actions=[]; old_probs=[]; rewards=[]; values=[]; dones=[]
        score=np.zeros(c.teams)
        for _ in range(c.max_steps):
            joint=[]
            features=[local_features(state,i,c) for i in range(c.teams)]
            for i in range(c.teams):
                actor=policy if i==learner else opponents[i]
                p=actor.probabilities(features[i])
                joint.append(int(rng.choice(len(Action),p=p)))
            if state.alive[learner]:
                x=features[learner]
                z=critic_features(state,learner,c)
                xs.append(x); zs.append(z); actions.append(joint[learner])
                old_probs.append(policy.probabilities(x)[joint[learner]])
                values.append(float(z@critic))
            was_alive=state.alive[learner]
            state,r,done=transition(state,joint,c)
            score+=r
            if was_alive:
                rewards.append(float(r[learner]))
                dones.append(done or not state.alive[learner])
            if done or not state.alive[learner]:
                break
        advantage,returns=gae(rewards,values,dones,0.0,cfg.gamma,cfg.gae_lambda)
        if len(advantage)>1:
            advantage=(advantage-advantage.mean())/(advantage.std()+1e-8)
        x=np.array(xs); z=np.array(zs)
        last_objective=0.0
        for _ in range(cfg.epochs):
            last_objective,gradient=clipped_objective_gradient(policy.weights,x,np.array(actions),
                np.array(old_probs),advantage,cfg.clip,cfg.entropy)
            policy.weights+=cfg.learning_rate*_limit(gradient,cfg.gradient_norm)
            error=z@critic-returns
            critic-=cfg.value_learning_rate*_limit(z.T@error/len(z),cfg.gradient_norm)
        if not np.all(np.isfinite(policy.weights)) or not np.all(np.isfinite(critic)):
            raise FloatingPointError('training diverged')
        if (episode+1)%cfg.snapshot_interval==0:
            pool.append(policy.copy())
            pool=pool[-cfg.pool_size:]
        history.append({'episode':episode+1,'learner':learner,'return':float(score[learner]),
                        'steps':state.step,'carrier':state.carrier,'objective':last_objective})
    return TrainingResult(policy,critic,history,tuple(p.weights.copy() for p in pool))


def save_training(result,path,simulation,config):
    """Explicit offline artifact; refuse overwrites and never activate on a robot."""
    payload={'schema':1,'algorithm':'competitive-centralized-critic-PPO-selfplay',
        'simulation':asdict(simulation),'training':asdict(config),
        'actor':result.policy.weights.tolist(),'critic':result.critic.tolist(),
        'history':result.history}
    with Path(path).open('x',encoding='utf-8') as stream:
        json.dump(payload,stream,ensure_ascii=False,indent=2,allow_nan=False)


def load_policy(path):
    data=json.loads(Path(path).read_text(encoding='utf-8'))
    if data.get('schema')!=1 or data.get('algorithm')!='competitive-centralized-critic-PPO-selfplay':
        raise ValueError('unsupported policy artifact')
    values=data['simulation']
    values['bounds']=tuple(values['bounds'])
    c=TacticalConfig(**values)
    policy=LinearPolicy(len(local_features(reset(c),0,c)),np.random.default_rng(0),data['actor'])
    return policy,c


def evaluate(policy,simulation,episodes=4,seed=100):
    """Held-out episodes against scripted baseline, all learner seats rotated."""
    from robot_navigation.mission2_tactical_sim import heuristic_action
    if type(episodes) is not int or episodes<1:
        raise ValueError('positive episodes required')
    rng=np.random.default_rng(seed)
    scores=[]
    wins=0
    for episode in range(episodes):
        seat=episode%simulation.teams
        state=reset(simulation)
        total=0.0
        for _ in range(simulation.max_steps):
            actions=[heuristic_action(state,i,simulation) for i in range(simulation.teams)]
            p=policy.probabilities(local_features(state,seat,simulation))
            actions[seat]=int(rng.choice(len(Action),p=p))
            state,r,done=transition(state,actions,simulation)
            total+=float(r[seat])
            if done:
                break
        wins+=int(state.carrier==seat)
        scores.append(total)
    return {'episodes':episodes,'wins':wins,'mean_return':float(np.mean(scores)),
            'warning':'toy model only; not evidence of real robot performance'}
