"""Final simulation thruster selection. Monotonic leases, no ROS dependency."""
import math


class BerthingOutput:
    def __init__(self, clock):
        self.clock = clock
        self.samples = {}
        self.boundary = clock()
        self.session = None
        self.grant = None

    def update(self, kind, data, ttl=.3):
        now = self.clock()
        if kind == 'state':
            session = tuple(data[k] for k in ('boot', 'execution', 'attempt', 'epoch', 'mode'))
            if session != self.session:
                self.session, self.boundary = session, now
        if kind == 'permit':
            grant = tuple(data[k] for k in ('boot', 'execution', 'attempt', 'epoch', 'revision', 'active'))
            if grant != self.grant:
                self.grant, self.boundary = grant, now
        self.samples[kind] = (data, now, now + ttl)

    def mode(self):
        return self.samples.get('state', ({},))[0].get('mode')

    def output(self, speed, max_thrust):
        zero = (0., 0., 0., 0.)
        mode = self.mode()
        if mode not in ('DOCK', 'UNDOCK'):
            return None  # Normal velocity controller remains the navigation source.
        now = self.clock()
        names = ('state', 'permit', 'gate', 'command', mode)
        if any(k not in self.samples or now > self.samples[k][2] for k in names):
            return zero
        state, permit, gate, command, backend = [self.samples[k][0] for k in names]
        identity = tuple(state[k] for k in ('execution', 'attempt', 'epoch'))
        if (not state['runnable'] or not state['execution'] or not permit['active']
                or not gate['permitted'] or command['intent'] == 0
                or state['boot'] != permit['boot']
                or identity != tuple(permit[k] for k in ('execution', 'attempt', 'epoch'))
                or identity != tuple(command[k] for k in ('execution', 'attempt', 'epoch'))
                or gate['boot'] != permit['gate_boot'] or command['boot'] != gate['boot']
                or gate['permit_boot'] != permit['boot']
                or gate['revision'] != permit['revision'] or gate['epoch'] != permit['epoch']):
            return zero
        # Orchestrator task_id is the unique execution token, never a reusable
        # business ID. A delayed packet from before pause cannot power a resume.
        if (self.samples[mode][1] < self.boundary
                or backend.get('task_id') != state['execution']
                or backend.get('goal_active') is not True or backend.get('inputs_ready') is not True):
            return zero
        arbiter = backend.get('arbiter') or {}
        if arbiter.get('publisher_conflict') or arbiter.get('state') == 'FAULT':
            return zero
        # Orchestrator status authorizes the task but is never a command cache.
        source = mode.lower()
        arbiter, received, expires = self.samples.get(source + '_command', ({}, 0., 0.))
        if (received < self.boundary or now >= expires
                or arbiter.get('task_id') != state['execution']
                or arbiter.get('publisher_conflict') or arbiter.get('state') != 'RUNNING'
                or arbiter.get('source') not in ('brake', source)
                or arbiter.get('source') != backend.get('requested_source')):
            return zero
        values = arbiter.get('values', [])
        if (not isinstance(values, list) or len(values) != 4
                or not all(isinstance(v, (int, float)) and math.isfinite(v) for v in values)
                or not math.isfinite(speed) or not math.isfinite(permit['cap'])
                or permit['cap'] <= 0 or speed > permit['cap'] + .05
                or not math.isfinite(max_thrust) or max_thrust <= 0
                or abs(values[0]) > max_thrust or abs(values[2]) > max_thrust
                or abs(values[1]) > math.pi or abs(values[3]) > math.pi):
            return zero
        return tuple(values)
