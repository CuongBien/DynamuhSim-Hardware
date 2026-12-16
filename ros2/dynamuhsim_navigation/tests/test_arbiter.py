import ast
import math
from pathlib import Path
import pytest
from dynamuhsim_control.arbiter import Arbiter, ZERO


class Clock:
    value=100.
    def __call__(self): return self.value


@pytest.fixture
def policy():
    clock=Clock(); a=Arbiter(enabled=True,clock=clock); a.connectivity(True)
    return a,clock


def test_default_gate_and_reconnect(policy):
    default=Arbiter(); default.connectivity(True)
    with pytest.raises(PermissionError): default.claim('manual')
    a,_=policy; old=a.claim('manual'); a.submit(old,1,(.05,0,0))
    assert a.output()==(.05,0,0)
    a.connectivity(False); a.connectivity(True)
    assert a.output()==ZERO
    with pytest.raises(PermissionError): a.submit(old,2,(.05,0,0))


def test_exclusivity_mode_switch_and_no_autonomous_before_goal(policy):
    a,_=policy; token=a.claim('manual')
    assert not a.autonomous((.1,0,0))
    a.submit(token,1,(.05,0,0))
    auto=a.claim('autonomous'); assert a.output()==ZERO
    assert not a.autonomous((.1,0,0))
    a.authorize_autonomous(auto)
    assert a.autonomous((.5,.5,1.))
    assert a.output()==(.1,.1,.3)
    with pytest.raises(PermissionError): a.submit(auto,1,(.05,0,0))
    assert a.output()==ZERO


@pytest.mark.parametrize('bad',[(math.nan,0,0),(0,math.inf,0),(.11,0,0),(True,0,0),('0',0,0),(0,0)])
def test_invalid_values_fail_closed(policy,bad):
    a,_=policy; token=a.claim('manual')
    with pytest.raises(ValueError): a.submit(token,1,bad)
    assert a.lease is None and a.output()==ZERO


def test_sequence_timeout_stop_priority(policy):
    a,clock=policy; token=a.claim('manual')
    a.submit(token,1,(.05,0,0))
    with pytest.raises(ValueError): a.submit(token,1,(.05,0,0))
    token=a.claim('manual');a.submit(token,1,(.05,0,0))
    clock.value+=.201
    assert a.output()==ZERO and a.lease is None
    token=a.claim('manual');a.submit(token,1,(.05,0,0));a.stop()
    assert a.output()==ZERO
    with pytest.raises(PermissionError): a.submit(token,2,(.05,0,0))


def test_heartbeat_never_repeats_old_nonzero(policy):
    a,clock=policy;token=a.claim('manual');a.submit(token,1,(.05,0,0))
    clock.value+=.15;a.heartbeat(token,2)
    clock.value+=.06
    assert a.output()==ZERO and a.lease is None


def test_zero_command_returns_to_idle_heartbeat_lease(policy):
    a,clock=policy;token=a.claim('manual')
    a.submit(token,1,(.05,0,0))
    a.submit(token,2,ZERO)
    clock.value+=.15;a.heartbeat(token,3)
    clock.value+=.15;a.heartbeat(token,4)
    assert a.output()==ZERO and a.lease==token and a.state=='MANUAL'


def test_publisher_conflict_and_zero_unlock(policy):
    a,_=policy;token=a.claim('manual');a.submit(token,1,(.05,0,0))
    a.connectivity(True,conflict=True)
    assert a.state=='FAULT' and a.output()==ZERO
    a.connectivity(True)
    assert a.output()==ZERO and a.lease is None


def test_launch_excludes_competing_owner_and_defaults_off():
    root=Path(__file__).resolve().parents[1]
    source=(root/'launch/navigation.launch.py').read_text()
    assert 'UnlessCondition(LaunchConfiguration("external_command_owner"))' in source
    assert '"enable_motor_output", default_value="false"' in source
    legacy=(root/'scripts/cmd_vel_bridge_node.py').read_text()
    assert 'CommandOwner' in legacy and 'create_publisher' not in legacy
    node=ast.parse((root/'dynamuhsim_control/ros_node.py').read_text())
    publishers=[n for n in ast.walk(node) if isinstance(n,ast.Call) and isinstance(n.func,ast.Attribute) and n.func.attr=='create_publisher']
    assert len(publishers)==1
