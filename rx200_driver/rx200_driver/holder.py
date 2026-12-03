"""The arm holder, and lifting clear of it before the waist rotates.

The lab arms sit in a cradle. While the arm is folded down into it, the
holder physically blocks base rotation: commanding the waist a few degrees
off centre made this arm pull 72-77 % of maximum torque with its `Moving`
flag clear and its position frozen, symmetrically in both directions, while
returning to centre was free at about 1 % load. No servo reported an error,
because a DYNAMIXEL will push against an obstruction until it overheats.

Lifting the arm out of the cradle frees the waist completely. Measured on a
real arm by recording the pose while it was moved by hand
(`tools/pose.py --record`):

    resting in the holder    shoulder -1.803    waist jams beyond +-0.11 rad
    just lifted clear        shoulder -1.401    waist free
    unfolded onto the table  shoulder +1.775    waist free
    lifted and rotated       shoulder -1.944    waist reached +3.278

Observed waist travel once clear was -0.920 to +3.278 rad, 4.20 rad in all,
against the roughly 0.23 rad band it had while seated.

The lift is therefore a *shoulder* move: raise the shoulder above the
measured clearance and the arm comes out of the cradle. The threshold here
carries margin beyond the -1.401 that was observed to work, because the
clearance depends on where the elbow and wrist happen to be folded, and
because this is the move that protects the servos from a stall.

Note that the last pose above is not commandable: at shoulder -1.944 and
waist +3.278 it is outside the limits on three joints at once. Soft limits
constrain goals, not where a human hand can leave the arm, so a hand-parked
arm can start outside the envelope it is allowed to drive within.
"""

from __future__ import annotations

#: Shoulder angle, in radians, at and above which the arm is clear of the
#: cradle. Measured clearance was -1.401; this keeps 0.10 rad of margin.
CLEAR_SHOULDER = -1.30

#: Below this the arm is treated as seated in the holder and must not rotate.
#: Deliberately *below* CLEAR_SHOULDER, giving hysteresis: the lift aims for
#: CLEAR_SHOULDER, and the arm only counts as seated again if it falls this
#: much further back. Without the gap, a lift that settled a hair short of
#: its target would flip straight back to "seated" and lock the waist.
SEATED_SHOULDER = -1.45

#: How far short of CLEAR_SHOULDER the lift may settle and still be done.
#: Position control is P-only, so a joint carrying the arm's weight parks a
#: little short of its goal; this absorbs that without accepting a lift that
#: barely crossed the seated threshold.
LIFT_TOLERANCE = 0.06

#: The joint whose angle decides whether the arm is clear.
LIFT_JOINT = "shoulder"

#: The joint the holder blocks while the arm is seated.
BLOCKED_JOINT = "waist"


def needs_lift(positions: dict[str, float]) -> bool:
    """True when the arm is folded low enough to be caught by the cradle.

    Unknown shoulder position is treated as needing a lift: the safe
    assumption about an arm whose pose you cannot read is that it is still
    in the holder.
    """

    shoulder = positions.get(LIFT_JOINT)
    if shoulder is None:
        return True
    return shoulder < SEATED_SHOULDER


def is_clear(positions: dict[str, float]) -> bool:
    """True when the arm is not seated in the cradle.

    This is the *safety* test -- may the blocked joint move? -- and so it
    uses the seated threshold. It is deliberately more permissive than
    `lift_done`: an arm that has drifted a little below its lift target is
    still out of the cradle.
    """

    shoulder = positions.get(LIFT_JOINT)
    return shoulder is not None and shoulder >= SEATED_SHOULDER


def lift_done(positions: dict[str, float]) -> bool:
    """True when a lift has reached its target, within tolerance.

    This is the *completion* test, judged against the lift's own target
    rather than the seated threshold. Judging completion by the seated
    threshold instead would stop the lift the instant it crossed out of the
    cradle, leaving the arm only marginally clear.
    """

    shoulder = positions.get(LIFT_JOINT)
    return shoulder is not None and shoulder >= CLEAR_SHOULDER - LIFT_TOLERANCE


def lift_targets(positions: dict[str, float]) -> dict[str, float]:
    """The goal for the lift: the lift joint, and nothing else.

    Raise first, *then* rotate. This returns only the lift joint on purpose.
    An earlier version returned the whole present pose with the shoulder
    raised, which meant the lift also re-commanded every other joint -- and
    on a real arm that rotated the waist into the holder at the same moment
    it was lifting, because the waist was sitting past the end of its
    single-turn range and its clamped goal was most of a revolution away.

    `write_goals` only writes the joints it is given, so leaving a joint out
    leaves its existing goal alone. One joint moves, nothing else is
    disturbed, and nothing can rotate while the arm is still in the cradle.
    """

    del positions  # deliberately unused: the lift depends on no other joint
    return {LIFT_JOINT: CLEAR_SHOULDER}
