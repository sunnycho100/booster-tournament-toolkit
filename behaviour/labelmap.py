"""Turn an agent's own decision labels into the three kinds the behaviour checks use, and into roles.

  clear   a clearing kick (the ball away from danger, no aim at a teammate)
  play    any other on-ball action: pass, dribble, shot, carry
  idle    off the ball: support, guard, wait, stopped

Roles (keeper, support, attack) feed the flip detectors. The default map (labelmap.json) covers Booster's starter
framework labels and common names; pass --labelmap FILE with your own JSON of the same shape for other agents.
Labels carry an optional kick suffix: "attack:shoot (kick -12 deg, p8.00)" (deg relative to the body)."""
import json
import os
import re

LBL = re.compile(r'^(\S+)(?: \((?:kick )?(-?[\d.]+) deg, p([\d.]+)\))?')
DEFAULT = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'labelmap.json')


class LabelMap:
    def __init__(self, path=None):
        d = json.load(open(path or DEFAULT))
        self.kinds = [(k, tuple(subs)) for k, subs in d['kinds']]
        self.roles = {r: tuple(subs) for r, subs in d['roles'].items()}

    @staticmethod
    def name(label):
        return (label or '').split(' (')[0]

    def kind(self, label):
        n = self.name(label)
        if not n:
            return 'idle'
        return next((k for k, subs in self.kinds if any(s in n for s in subs)), 'play')

    def off_ball(self, label):
        return self.kind(label) == 'idle'

    def role(self, label):
        n = self.name(label)
        return next((r for r, subs in self.roles.items() if any(s in n for s in subs)), None)

    @staticmethod
    def kick(label):
        """(kick angle deg relative to the body, power) of a label, or None."""
        m = LBL.match(label or '')
        return (float(m.group(2)), float(m.group(3))) if m and m.group(2) else None


def fmt(label, kick):
    """An adapter's (label, kick) as the label string the tools store."""
    import math
    return str(label) + (f" (kick {math.degrees(kick[0]):.0f} deg, p{kick[1]:.2f})" if kick else '')
