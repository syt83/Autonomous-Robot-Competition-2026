"""Algorithm contracts and numerical regressions, not physical validation."""
from dataclasses import replace
from pathlib import Path
import math
import sys
import numpy as np
import pytest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from robot_navigation.mission2_tactical_sim import (
    Action,TacticalConfig,TacticalState,reset,transition,local_features,critic_features,
)
from robot_navigation.mission2_mcts_experiment import TacticalMCTS,SearchConfig,Mission2MCTSExperiment
from robot_navigation.mission2_selfplay_experiment import (
    LinearPolicy,PPOConfig,gae,clipped_objective_gradient,train,save_training,load_policy,evaluate,
)
from robot_navigation.mission2_bt_experiment import ExperimentObservation,Decision,FilteredOpponent
from robot_navigation.mission2_review_experiment import ReviewInput


def test_reset_and_transition_do_not_mutate_input():
    c=TacticalConfig()
    s=reset(c)
    out,r,done=transition(s,[Action.APPROACH]*4,c)
    assert s.step==0 and out.step==1
    assert out.positions!=s.positions
    assert r.shape==(4,) and not done


def test_unique_capture_and_terminal_competitive_rewards():
    c=TacticalConfig(teams=2,max_steps=1)
    s=TacticalState(((1.6,1.8),(2.8,2.8)),alive=(True,True))
    out,r,done=transition(s,[Action.HOLD]*2,c)
    assert done and out.carrier==0
    assert r[0]>0 and r[1]<0


def test_simultaneous_capture_does_not_favor_low_index():
    c=TacticalConfig(teams=2)
    s=TacticalState(((1.56,1.8),(2.04,1.8)),alive=(True,True))
    out,_,_=transition(s,[Action.HOLD]*2,c)
    assert out.carrier==-1


def test_eliminated_carrier_cube_is_relocated():
    c=TacticalConfig(teams=2)
    s=TacticalState(((0.5,1.8),(2.8,2.8)),(0.5,1.8),0,(True,True))
    out,r,_=transition(s,[Action.HOLD]*2,c)
    assert not out.alive[0] and out.carrier==-1
    assert out.cube_xy==(1.8,1.8) and r[0]<0


def test_swept_collision_prevents_tunneling():
    c=TacticalConfig(teams=2,speed_mps=4.0,dt_s=1.0)
    s=TacticalState(((1.0,1.8),(2.6,1.8)),alive=(True,True))
    out,_,_=transition(s,[Action.APPROACH]*2,c)
    assert out.positions==s.positions


def test_finished_simulation_has_no_repeated_terminal_reward():
    c=TacticalConfig(teams=2,max_steps=1)
    s=replace(reset(c),step=1)
    out,r,done=transition(s,[Action.HOLD]*2,c)
    assert out is s and done and np.all(r==0)


def test_mcts_reproducible_and_budgeted():
    c=TacticalConfig(teams=2)
    cfg=SearchConfig(iterations=20,depth=3,seed=10)
    one=TacticalMCTS(c,cfg).choose(reset(c))
    two=TacticalMCTS(c,cfg).choose(reset(c))
    assert one==two and sum(one.visits)==20
    assert all(math.isfinite(v) for v in one.values)


def test_mcts_immediate_reward_not_lost_in_backup():
    c=TacticalConfig(teams=2,max_steps=1)
    s=TacticalState(((2.03,1.8),(0.8,0.8)),cube_xy=(2.3,1.8),alive=(True,True))
    result=TacticalMCTS(c,SearchConfig(iterations=70,depth=1)).choose(s)
    assert result.action==Action.APPROACH
    assert result.values[int(Action.APPROACH)]>result.values[int(Action.HOLD)]


@pytest.mark.parametrize('teams',[3,4])
def test_feature_dimensions(teams):
    c=TacticalConfig(teams=teams)
    s=reset(c)
    assert local_features(s,0,c).shape==(12,)
    assert critic_features(s,0,c).shape==critic_features(s,teams-1,c).shape
    assert not np.array_equal(critic_features(s,0,c),critic_features(s,1,c))


def test_gae_terminal_cuts_bootstrap():
    a,ret=gae([1,2],[0,0],[False,True],100,1,1)
    np.testing.assert_allclose(a,[3,2])
    np.testing.assert_allclose(ret,[3,2])


def test_ppo_gradient_matches_finite_difference():
    rng=np.random.default_rng(1)
    x=rng.normal(size=(5,3))
    w=rng.normal(0,0.1,(3,len(Action)))
    policy=LinearPolicy(3,rng,w)
    actions=np.array([0,1,2,3,4])
    old=policy.probabilities(x)[np.arange(5),actions]
    advantages=np.array([1,-1,0.4,0.8,-0.5])
    _,grad=clipped_objective_gradient(w,x,actions,old,advantages,0.2,0.03)
    for i,j in [(0,0),(1,3),(2,6)]:
        plus=w.copy();minus=w.copy();eps=1e-6
        plus[i,j]+=eps;minus[i,j]-=eps
        a,_=clipped_objective_gradient(plus,x,actions,old,advantages,0.2,0.03)
        b,_=clipped_objective_gradient(minus,x,actions,old,advantages,0.2,0.03)
        assert grad[i,j]==pytest.approx((a-b)/(2*eps),abs=1e-7)


def test_clipped_advantage_has_zero_policy_gradient():
    x=np.ones((1,1));w=np.zeros((1,len(Action)))
    # chosen probability is 1/7, old is 1/14 => ratio=2, positive clipped advantage.
    _,g=clipped_objective_gradient(w,x,np.array([0]),np.array([1/14]),np.array([1]),0.2)
    np.testing.assert_allclose(g,0)


def test_training_is_reproducible_and_snapshots_are_frozen(tmp_path):
    c=TacticalConfig(teams=2,max_steps=12)
    cfg=PPOConfig(episodes=4,epochs=2,snapshot_interval=1,pool_size=3)
    first=train(c,cfg);second=train(c,cfg)
    np.testing.assert_allclose(first.policy.weights,second.policy.weights)
    assert first.history==second.history and len(first.snapshots)==3
    initial=LinearPolicy(12,np.random.default_rng(cfg.seed))
    assert not np.array_equal(initial.weights,first.policy.weights)
    assert not np.shares_memory(first.snapshots[-1],first.policy.weights)
    assert np.all(np.isfinite(first.critic))
    path=tmp_path/'policy.json'
    save_training(first,path,c,cfg)
    policy,loaded=load_policy(path)
    np.testing.assert_allclose(policy.weights,first.policy.weights)
    assert loaded==c
    with pytest.raises(FileExistsError):
        save_training(first,path,c,cfg)
    assert evaluate(policy,c,episodes=2)['episodes']==2


def input_frame():
    o=ExperimentObservation(now_s=0,elapsed_s=0,enabled=True,scan_age_s=0,
        clearances_m=(2.0,)*8,boundary_valid=False,boundary_age_s=math.inf,
        boundary_distance_m=None,boundary_bearing_rad=None,
        robot_pose_world=(1.8,1.8,0),possession=False,cube_age_s=0,
        cube_range_m=0.7,cube_bearing_rad=0,cube_confidence=0.95)
    return ReviewInput(o,start_signal=True,grasp_confirmed=False,grasp_age_s=0,
        pose_age_s=0,inner_bounds=(0.4,3.2,0.4,3.2),bounds_age_s=0,bounds_trusted=True)


def test_mcts_cannot_override_start_guard():
    ctl=Mission2MCTSExperiment()
    result=ctl.step(replace(input_frame(),start_signal=False))
    assert result.action=='WAIT_START' and ctl.last_search is None


def test_missing_rivals_fall_back_to_bt():
    ctl=Mission2MCTSExperiment()
    result=ctl.step(input_frame())
    assert result.action=='CUBE_APPROACH' and ctl.last_search is None


def test_mcts_output_still_passes_final_guard(monkeypatch):
    ctl=Mission2MCTSExperiment(search=SearchConfig(iterations=7,depth=1))
    tracks=tuple(FilteredOpponent(str(i),x,y,0,0,0.95,0,None)
        for i,(x,y) in enumerate([(0.8,0.8),(2.8,2.8),(0.8,2.8)]))
    base=Decision('CUBE_APPROACH',0.05,0,'BT','test','UNKNOWN',tracks)
    monkeypatch.setattr(ctl.guard,'step',lambda _:base)
    monkeypatch.setattr(TacticalMCTS,'choose',lambda *args:
        __import__('robot_navigation.mission2_mcts_experiment',fromlist=['SearchResult']).SearchResult(Action.APPROACH,(),()))
    monkeypatch.setattr(ctl.guard,'validate_command',lambda *args:False)
    assert ctl.step(input_frame()).action=='MCTS_REJECTED'


@pytest.mark.parametrize('factory',[lambda:TacticalConfig(teams=5),lambda:SearchConfig(iterations=0),
    lambda:PPOConfig(clip=1),lambda:PPOConfig(epochs=0)])
def test_invalid_configs(factory):
    with pytest.raises(ValueError):
        factory()


def test_search_error_produces_zero_command(monkeypatch):
    ctl=Mission2MCTSExperiment()
    def fail(_):
        raise ValueError('invalid model')
    monkeypatch.setattr(ctl,'_step',fail)
    result=ctl.step(input_frame())
    assert result.action=='MCTS_ERROR_STOP'
    assert result.linear_mps==result.angular_rps==0


def test_real_hierarchy_invokes_search_with_complete_tracks():
    from robot_navigation.mission2_bt_experiment import OpponentMeasurement
    ctl=Mission2MCTSExperiment(search=SearchConfig(iterations=7,depth=1))
    d=input_frame()
    measurements=tuple(OpponentMeasurement(str(i),x,y,0.95) for i,(x,y) in
                       enumerate([(0.8,0.8),(2.8,2.8),(0.8,2.8)]))
    result=ctl.step(replace(d,observation=replace(d.observation,opponent_measurements=measurements)))
    assert ctl.last_search is not None
    assert result.action.startswith('MCTS_')
    assert 0<=result.linear_mps<=ctl.guard.cfg.max_speed_mps
