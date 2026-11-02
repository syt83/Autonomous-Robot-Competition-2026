"""Run actual runtime method bodies with fake I/O, not a ROS graph."""
import ast
from dataclasses import fields
import math
from pathlib import Path
import sys
from types import SimpleNamespace
import pytest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from mission2.controller import Mission2Config
from robot_navigation.mission2_bt_experiment import BehaviorTreeConfig, MPPIConfig, OpponentFilterConfig
from robot_navigation.mission2_lidar_opponents import LidarOpponentConfig
CAMERA=Path(__file__).resolve().parents[4]/'tests/camera/cube_perception'
MISSION2=Path(__file__).resolve().parents[4]/'tests/mission2/mission2'
SOURCES={'mission2_node.py':MISSION2/'node.py'}


def class_ast(filename):
    return next(n for n in ast.parse(SOURCES.get(filename,CAMERA/filename).read_text()).body if isinstance(n,ast.ClassDef))


def method(filename,name):
    func=next(n for n in class_ast(filename).body if isinstance(n,ast.FunctionDef) and n.name==name)
    scope={'math':math}
    exec(compile(ast.Module(body=[func],type_ignores=[]),filename,'exec'),scope)
    return scope[name]


def fake_runtime():
    events=[]
    node=SimpleNamespace(enabled=True,fault='',pose=(0,0,0),pose_received_at=10,
        capture_pending=False,capture_started_at=None,start_requested=False,open_started_at=None,
        now=lambda:10,get_parameter=lambda _:SimpleNamespace(value=0.5),
        get_logger=lambda:SimpleNamespace(error=lambda _:None),
        _publish=lambda *args:events.append(('velocity',args)),
        _publish_stop=lambda:events.append(('velocity',(0.0,0.0))),
        _publish_status=lambda *args:events.append(('status',args)),
        _status=lambda *args:events.append(('status',args)))
    def fault(message):
        node.fault=message
        node.enabled=False
        node.start_requested=False
        events.append(('velocity',(0.0,0.0)))
    node._latch_fault=fault
    return node,events


def test_stale_odometry_guard_reachable():
    node,events=fake_runtime()
    node.pose_received_at=0
    method('mission2_node.py','on_timer')(node)
    assert events[0]==('velocity',(0.0,0.0))
    assert 'odometry' in events[-1][1][1]


def test_gripper_timeout_reachable():
    node,events=fake_runtime()
    node.capture_pending=True
    node.capture_started_at=0
    method('mission2_node.py','on_timer')(node)
    assert node.enabled is False
    assert 'timeout' in node.fault
    assert ('velocity',(0.0,0.0)) in events


def test_initial_open_timeout_stops():
    node,events=fake_runtime()
    node.enabled=False
    node.start_requested=True
    node.open_started_at=0
    method('mission2_bt_experiment_node.py','on_timer')(node)
    assert node.fault
    assert node.start_requested is False
    assert ('velocity',(0.0,0.0)) in events


@pytest.mark.parametrize('filename',['mission2_node.py','mission2_bt_experiment_node.py'])
def test_disabled_start_ignores_callback(filename):
    node,_=fake_runtime()
    method(filename,'_on_opened')(node,object())
    assert node.start_requested is False


def test_no_duplicate_parameter_declarations():
    init=next(n for n in class_ast('mission2_bt_experiment_node.py').body if isinstance(n,ast.FunctionDef) and n.name=='__init__')
    body=[]
    for stmt in init.body[1:]:
        if isinstance(stmt,ast.Assign) and any(isinstance(t,ast.Name) and t.id=='mission_cfg' for t in stmt.targets):
            break
        body.append(stmt)
    names=set()
    def declare(name,value):
        if name in names:
            raise AssertionError(f'duplicate parameter: {name}')
        names.add(name)
    scope={'self':SimpleNamespace(declare_parameter=declare),'fields':fields,
        'Mission2Config':Mission2Config,'BehaviorTreeConfig':BehaviorTreeConfig,
        'OpponentFilterConfig':OpponentFilterConfig,'MPPIConfig':MPPIConfig,
        'LidarOpponentConfig':LidarOpponentConfig}
    exec(compile(ast.Module(body=body,type_ignores=[]),'declarations','exec'),scope)
    assert 'capture_retry_limit' in names
