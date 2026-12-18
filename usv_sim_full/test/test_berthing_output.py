"""Safety leases at the only final thruster publisher; no ROS required."""
import copy
import pytest
from usv_sim_full.berthing_output import BerthingOutput


@pytest.fixture
def mux():
    now = [0.]
    gate = BerthingOutput(lambda: now[0])
    identity = dict(execution='run-1', attempt='attempt-1', epoch=1)
    data = dict(
        state=dict(**identity, boot='coordinator', mode='DOCK', runnable=True),
        permit=dict(**identity, boot='coordinator', gate_boot='gate', revision=2, active=True, cap=1.),
        gate=dict(boot='gate', permit_boot='coordinator', revision=2, epoch=1, permitted=True),
        command=dict(**identity, boot='gate', intent=1),
        dock_command=dict(task_id='run-1', state='RUNNING', source='dock', values=[10., .2, 20., -.2]),
        DOCK=dict(task_id='run-1', goal_active=True, inputs_ready=True, requested_source='dock',
                  arbiter=dict(state='RUNNING', publisher_conflict='', values=[10., .2, 20., -.2])))
    for key, value in data.items():
        gate.update(key, copy.deepcopy(value))
    return gate, now, data


def test_accepts_only_current_berthing_and_never_overrides_navigation(mux):
    gate, _, data = mux
    assert gate.output(.5, 100.) == (10., .2, 20., -.2)
    data['state']['mode'] = 'NAVIGATION'
    gate.update('state', data['state'])
    assert gate.output(.5, 100.) is None


@pytest.mark.parametrize('kind,field,value', [
    ('state', 'runnable', False), ('permit', 'active', False), ('gate', 'permitted', False),
    ('permit', 'gate_boot', 'old-gate'), ('permit', 'epoch', 0), ('command', 'execution', 'old-run'),
    ('command', 'intent', 0), ('gate', 'revision', 1), ('gate', 'permit_boot', 'old-coordinator'),
    ('DOCK', 'task_id', 'old-run'), ('DOCK', 'goal_active', False), ('DOCK', 'inputs_ready', False),
    ('DOCK', 'requested_source', 'stop'), ('dock_command', 'task_id', 'old-run'),
    ('dock_command', 'state', 'SWITCHING'), ('dock_command', 'source', 'brake'),
    ('dock_command', 'publisher_conflict', 'second publisher'),
])
def test_mismatched_identity_revocation_and_bad_inputs_zero_output(mux, kind, field, value):
    gate, _, data = mux
    data[kind][field] = value
    gate.update(kind, data[kind])
    assert gate.output(.5, 100.) == (0., 0., 0., 0.)


@pytest.mark.parametrize('kind', ['state', 'permit', 'gate', 'command', 'DOCK', 'dock_command'])
def test_every_input_must_remain_fresh(mux, kind):
    gate, now, data = mux
    now[0] = .4
    for key in data:
        if key != kind:
            gate.update(key, data[key])
    assert gate.output(.5, 100.) == (0., 0., 0., 0.)


@pytest.mark.parametrize('values', [[float('nan'), 0, 0, 0], [1000., 0, 0, 0],
                                   [1, 4., 0, 0], [], [1, 2, 3]])
def test_invalid_or_out_of_bounds_candidate_cannot_reach_actuators(mux, values):
    gate, _, data = mux
    data['dock_command']['values'] = values
    gate.update('dock_command', data['dock_command'])
    assert gate.output(.5, 100.) == (0., 0., 0., 0.)


def test_status_cannot_replay_or_replace_a_docking_command(mux):
    gate, now, data = mux
    data['DOCK']['arbiter']['values'] = [0.] * 4
    gate.update('DOCK', data['DOCK'])
    gate.update('dock_command', data['dock_command'], ttl=.15)
    assert gate.output(.5, 100.) == (10., .2, 20., -.2)
    now[0] = .15
    gate.update('DOCK', data['DOCK'])
    assert gate.output(.5, 100.) == (0., 0., 0., 0.)


def test_overspeed_and_reused_business_task_do_not_bypass_lease(mux):
    gate, now, data = mux
    assert gate.output(2., 100.) == (0., 0., 0., 0.)
    now[0] = .1
    for kind in ('state', 'permit', 'command'):
        data[kind]['execution'] = 'run-2'
        gate.update(kind, data[kind])
    # Cached backend packet from run-1 must not be used by a resumed task.
    assert gate.output(.5, 100.) == (0., 0., 0., 0.)


def test_undock_uses_only_its_own_candidate(mux):
    gate, _, data = mux
    data['state']['mode'] = 'UNDOCK'
    gate.update('state', data['state'])
    assert gate.output(.5, 100.) == (0., 0., 0., 0.)
    gate.update('UNDOCK', dict(data['DOCK'], requested_source='undock'))
    assert gate.output(.5, 100.) == (0., 0., 0., 0.)
    gate.update('undock_command', dict(data['dock_command'], source='undock'))
    assert gate.output(.5, 100.) == (10., .2, 20., -.2)
