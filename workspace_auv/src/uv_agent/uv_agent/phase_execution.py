"""Short, revocable executive leases; every action still passes the live guard.

This is an executive skill, not a second motion writer. Visual decisions and
contact approaches always return to the model. A lease never carries across a
checkpoint, a gate leg, a recovery, or an unsuccessful action.
"""
import time

from .policy import Decision

PHASES = frozenset({'dive', 'transit', 'acquire', 'cross', 'return_departure',
                   'turn_to_return', 'turn_to_forward', 'flare_retreat'})
CATALOG = dict(name='execute_phase', description=(
    'Delegate the CURRENT checked route for at most four local actions / 60 seconds. '
    'The host refreshes telemetry and rechecks each action; stops on phase change, '
    'recovery, failure or lease expiry. Prefer this on a clear stable route. '
    'Unavailable for visual gate alignment, blue search and flare approach.'),
    params={'phase': {'type': 'str', 'required': True, 'enum': sorted(PHASES)}})


def identity(obs):
    g = obs.get('mission_guard', {})
    return (tuple(g.get(k) for k in ('phase', 'round', 'gate_traversals', 'travel_direction',
                                    'recovery_attempt', 'recovery_strategy')),
            tuple(obs.get('pose', {}).get('origin') or ()))


def eligible(obs):
    g = obs.get('mission_guard', {})
    p, s = obs.get('pose', {}), obs.get('safety', {})
    return (g.get('phase') in PHASES and not g.get('failure')
            and not g.get('recovery_hold') and not g.get('recovery_attempt')
            and p.get('valid') is True and 0 <= p.get('stamp_age_s', 99) <= .5
            and s.get('actuation_enabled') is True and not s.get('estop')
            and obs.get('camera_ok', {}).get('front') is True
            and obs.get('last_skill', {}).get('ok') is True)


class PhaseExecution:
    def __init__(self, clock=time.monotonic):
        self.clock = clock
        self.clear()

    def clear(self):
        self.key = None
        self.remaining = 0
        self.deadline = 0

    def arm(self, requested, obs):
        self.clear()
        if requested != obs.get('mission_guard', {}).get('phase') or not eligible(obs):
            return False
        self.key, self.remaining, self.deadline = identity(obs), 4, self.clock() + 60
        return True

    def valid(self, obs, guard):
        if (not self.remaining or self.clock() >= self.deadline - 5
                or identity(obs) != self.key or not eligible(obs)):
            return False
        leg = getattr(guard, 'leg', guard)
        if obs['mission_guard']['phase'] == 'cross' and not (
                leg.cross_started and leg.cross_valid and leg.entry_authority):
            return False
        return True

    def next(self, obs, guard):
        if not self.valid(obs, guard):
            self.clear()
            return None
        ref = guard.recommend(obs)
        if ref.kind != 'action' or ref.skill not in ('move_body', 'turn_body', 'look_at_point', 'travel_world'):
            self.clear()
            return None
        # The ordinary enforce() path revalidates this against a second fresh
        # snapshot before dispatch; permissions are never cached here.
        return Decision(kind='action', skill=ref.skill, params=dict(ref.params),
                        thought='Execute the model-authorized current phase route.', backend='local_phase')

    def record_result(self, result):
        self.remaining -= 1
        if not result.get('success'):
            self.clear()
