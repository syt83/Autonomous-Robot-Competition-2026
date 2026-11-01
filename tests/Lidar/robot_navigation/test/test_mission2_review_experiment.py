"""Synthetic tests only; no ROS or motors involved."""
from dataclasses import replace
from pathlib import Path
import math
import sys
import pytest
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from robot_navigation.mission2_bt_experiment import Decision, ExperimentObservation, FilteredOpponent
from robot_navigation.mission2_review_experiment import Mission2ReviewExperiment, ReviewConfig, ReviewInput


def sample(now=0.0):
    o = ExperimentObservation(now_s=now, elapsed_s=9999, enabled=True,
        scan_age_s=0.0, clearances_m=(2.0,)*8, boundary_valid=False,
        boundary_age_s=math.inf, boundary_distance_m=None, boundary_bearing_rad=None,
        robot_pose_world=(1.8,1.8,0.0), possession=True,
        cube_range_m=0.8, cube_bearing_rad=0.0, cube_confidence=0.95, cube_age_s=0.0)
    return ReviewInput(o, start_signal=True, grasp_confirmed=False, grasp_age_s=0.0,
        pose_age_s=0.0, inner_bounds=(0.4,3.2,0.4,3.2), bounds_age_s=0.0, bounds_trusted=True)


def command(v=0.08, w=0.0, tracks=()):
    return Decision('PROPOSAL',v,w,'test','synthetic','UNKNOWN',tracks)


def test_wait_for_start():
    r = Mission2ReviewExperiment().step(replace(sample(),start_signal=False))
    assert r.action == 'WAIT_START'
    assert r.linear_mps == r.angular_rps == 0


@pytest.mark.parametrize('duration',[300.0,180.0])
def test_timer_starts_at_event_and_finish_latches(duration):
    ctl=Mission2ReviewExperiment(ReviewConfig(duration_s=duration))
    ctl.step(sample(100))
    assert ctl.step(sample(100+duration-0.01)).action != 'FINISHED'
    assert ctl.step(sample(100+duration)).action == 'FINISHED'
    assert ctl.step(sample(101+duration)).action == 'FINISHED'


def test_sensor_dropout_recovers_without_resetting_timer():
    ctl=Mission2ReviewExperiment()
    ctl.step(sample(10))
    d=sample(11)
    assert ctl.step(replace(d,observation=replace(d.observation,scan_age_s=1))).action=='SAFE_STOP'
    assert ctl.step(sample(12)).action=='CUBE_APPROACH'
    assert ctl.started_at==10
    assert ctl.step(sample(310)).action=='FINISHED'


@pytest.mark.parametrize('teams',[3,4])
def test_team_count(teams):
    ctl=Mission2ReviewExperiment(ReviewConfig(teams=teams))
    assert ctl.core.cfg.expected_opponents==teams-1
    assert ctl.core.mission_cfg.expected_opponents==teams-1


def test_latched_close_response_does_not_replace_grasp_feedback():
    assert sample().observation.possession is True
    assert Mission2ReviewExperiment().step(replace(sample(),grasp_confirmed=None)).action=='VERIFY_GRASP'


def test_grasp_loss_exits_defend():
    ctl=Mission2ReviewExperiment()
    assert ctl.step(replace(sample(),grasp_confirmed=True)).action=='DEFEND'
    assert ctl.step(sample(0.1)).action=='CUBE_APPROACH'


def test_stale_grasp_feedback():
    assert Mission2ReviewExperiment().step(replace(sample(),grasp_confirmed=True,grasp_age_s=1)).action=='VERIFY_GRASP'


@pytest.mark.parametrize('change',[
    {'bounds_trusted':False},{'bounds_age_s':1.0},{'pose_age_s':1.0},
    {'inner_bounds':None},{'inner_bounds':(3.2,0.4,0.4,3.2)}])
def test_no_line_is_not_safe_without_trusted_localization(change):
    assert Mission2ReviewExperiment().step(replace(sample(),**change)).action=='LOCALIZATION_STOP'


def test_missing_line_with_trusted_localization():
    assert Mission2ReviewExperiment().step(sample()).action=='CUBE_APPROACH'


@pytest.mark.parametrize('pose',[(0.65,1.8,0),(2.95,1.8,0),(1.8,0.65,0),(1.8,2.95,0)])
def test_four_boundaries_include_footprint(pose):
    d=sample()
    assert Mission2ReviewExperiment().step(replace(d,observation=replace(d.observation,robot_pose_world=pose))).action=='BOUNDARY_STOP'


def test_visible_close_line_overrides_map():
    d=sample()
    o=replace(d.observation,boundary_valid=True,boundary_age_s=0.0,
              boundary_distance_m=0.25,boundary_bearing_rad=0.0)
    assert Mission2ReviewExperiment().step(replace(d,observation=o)).action=='BOUNDARY_STOP'


def test_clock_reversal_latches():
    ctl=Mission2ReviewExperiment()
    ctl.step(sample(10))
    assert ctl.step(sample(9)).action=='CLOCK_FAULT'
    assert ctl.step(sample(11)).action=='CLOCK_FAULT'


@pytest.mark.parametrize('v,w',[(float('nan'),0),(0,float('inf')),(-0.01,0),(0.09,0),(0,0.6)])
def test_invalid_final_commands(v,w):
    d=sample()
    assert not Mission2ReviewExperiment().validate_command(d.observation,command(v,w),d.inner_bounds)


def test_final_boundary_rollout():
    d=sample()
    o=replace(d.observation,robot_pose_world=(2.84,1.8,0))
    assert not Mission2ReviewExperiment().validate_command(o,command(),d.inner_bounds)


def test_approaching_opponent():
    d=sample()
    rival=FilteredOpponent('r1',2.6,1.8,-0.8,0,0.95,0,None)
    assert not Mission2ReviewExperiment().validate_command(d.observation,command(tracks=(rival,)),d.inner_bounds)


def test_unsafe_core_proposal_rejected(monkeypatch):
    ctl=Mission2ReviewExperiment()
    monkeypatch.setattr(ctl.core,'step',lambda _:command(0.3))
    assert ctl.step(sample()).action=='COMMAND_REJECTED'


def test_clear_command_accepted():
    d=sample()
    assert Mission2ReviewExperiment().validate_command(d.observation,command(),d.inner_bounds)


@pytest.mark.parametrize('values',[{'duration_s':0},{'teams':5},{'max_speed_mps':float('nan')}])
def test_invalid_config(values):
    with pytest.raises(ValueError):
        ReviewConfig(**values)


def test_yaml_config_and_carrier_evidence_pipeline():
    from robot_navigation.mission2_review_experiment import load_review_config
    from robot_navigation.mission2_bt_experiment import OpponentMeasurement
    cfg=load_review_config(Path(__file__).resolve().parents[1]/'config/mission2_review_experiment.yaml')
    ctl=Mission2ReviewExperiment(cfg)
    results=[]
    for t in (0.0,0.1,0.2):
        results=ctl.core.tracker.update(t,(OpponentMeasurement('r1',2.8,1.8,0.8,True,0.8),))
    assert results[0].has_cube is True


def test_final_visible_line_rollout_rejected():
    d=sample()
    o=replace(d.observation,boundary_valid=True,boundary_age_s=0,
              boundary_distance_m=0.36,boundary_bearing_rad=0)
    assert not Mission2ReviewExperiment().validate_command(o,command(),d.inner_bounds)


def test_unknown_sector_blocks_translation():
    d=sample()
    o=replace(d.observation,clearances_m=(0.0,)+(2.0,)*7)
    assert not Mission2ReviewExperiment().validate_command(o,command(),d.inner_bounds)
