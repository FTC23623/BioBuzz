"""
Monte Carlo estimate of how reliable each auto is (F, G, H, H Outer Hive, Gold).

It plays each auto's step list thousands of times against a simple model of the field and
counts what happened. NOTHING here is measured on the robot: every number in ASSUMPTIONS is a
guess. Change them as real numbers come in (StepLog/TipLog) and run again:

    python3 tools/sim/auto_reliability.py            # the table
    python3 tools/sim/auto_reliability.py --runs 50000
    python3 tools/sim/auto_reliability.py --set false_chance=0.001 --set see_chance=0.4
    python3 tools/sim/auto_reliability.py --set ball_leave_chance=0.7     # launches come up short

The model of the hive: one side is up at a time, the garden side at START. A launch into the
side that is up scores and (usually) tips the hive to the other side. The partner works the
other side: some seconds after their side comes up, they launch and tip it back.
"""
import argparse
import math
import random

ASSUMPTIONS = dict(
    auto_seconds=30.0,
    speed_min=35.0, speed_max=56.0,      # average top speed in a run, in/s (56 = tuned strafe top speed)
    accel=50.0, settle=0.3,              # in/s^2, and seconds to settle at the end of a drive
    first_spin_up=(1.0, 2.5),            # seconds before the gates open, first launch
    spin_up=(0.3, 1.0),                  # later launches (wheels already turning)
    offset_turn=0.3,                     # the 4 degree pollen turn
    empty_seconds=(1.2, 2.5),            # gates open until the switches read empty
    jam_chance=0.10, jam_seconds=4.0,    # a ball hangs up: the launch runs to its time limit
    launch_needs=1.0,                    # gates must be open this long before the buzzer to count
    tip_chance=0.90,                     # the PARTNER's launch tips the hive
    tip_by_scored=(0.0, 0.3, 0.6, 0.9),  # OUR launch tips it, by balls scored: 0, 1, 2, 3 or more
    preload=3, capacity=4,               # balls at START; the most the robot holds
    garden_row=4, flower_balls=3, fed_balls=2,
    pickup_chance=0.85,                  # each ball of a pickup really comes in
    ball_leave_chance=1.0,               # each ball on board really leaves in a launch
    ball_score_chance=0.85,              # each ball that leaves goes in (when the side is up)
    see_chance=0.60,                     # per look, the camera reads the side that is really up
    see_chance_loop=0.30,                # per loop for CHECK_TIPPED (nearest tag only)
    false_chance=0.01,                   # per look, the camera reads the wrong side
    flower_seconds=(2.0, 2.6), flower_retry_chance=0.15,
    fed_chance=0.90, fed_after=(1.0, 4.0),   # the human player feeds, seconds after we arrive
    stuck_chance=0.03, stuck_extra=1.5,  # per drive: held up, then the path gives up
)

PARTNERS = {
    "good partner": dict(active=True, delay=(2.0, 5.0), launches=3),
    "slow partner": dict(active=True, delay=(6.0, 12.0), launches=2),
    "no partner":   dict(active=False, delay=(0, 0), launches=0),
}

P = (lambda a, b: (a, b))
S_F = P(62, 132.5); L3 = P(31.33, 118.74); HF = P(46.4, 126); HL = P(15.15, 114.74); HR = P(15.15, 95.74)
S_G = P(53, 9); L1 = P(41, 12); GL2 = P(35.89, 18.07); GF = P(12.5, 46.82); GFI = P(11.5, 46.82)
TD = P(22.03, 46.91); FL2 = P(43.72, 125); HFG = P(46.4, 127); TS = P(58.8, 42.32); TE = P(58.53, 99.91)
RU = P(35, 8); CO = P(6, 8); TURN = P(40, 14); LANE = P(24, 70); HN = P(12.15, 114.74)
GARDEN, FLOWER = "garden", "flower"


def other(side):
    return FLOWER if side == GARDEN else GARDEN


class Run:
    def __init__(self, a, partner, our_side):
        self.a, self.t = a, 0.0
        self.v = random.uniform(a["speed_min"], a["speed_max"])
        self.up = GARDEN                 # the side that is up
        self.partner, self.partner_side = partner, other(our_side)
        self.partner_left = partner["launches"]
        self.partner_at = None
        self.launches = 0
        self.good = self.wasted = self.skipped = self.late = self.tips = 0
        self.balls = a["preload"]
        self.scored = self.balls_wasted = self.empty = 0
        self.parked = False
        self._plan_partner(0.0)

    # ---- the hive -------------------------------------------------------------------------
    def _plan_partner(self, since):
        if self.partner["active"] and self.partner_left > 0 and self.up == self.partner_side:
            self.partner_at = since + random.uniform(*self.partner["delay"])
        else:
            self.partner_at = None

    def side_up(self, t):
        while self.partner_at is not None and self.partner_at <= t:
            when = self.partner_at
            self.partner_left -= 1
            if random.random() < self.a["tip_chance"]:
                self.up = other(self.up)
            self._plan_partner(when)
        return self.up

    # ---- steps ----------------------------------------------------------------------------
    def drive(self, p, q=None, inches=None):
        d = inches if inches is not None else math.hypot(p[0] - q[0], p[1] - q[1])
        a = self.a["accel"]
        seconds = 2 * math.sqrt(d / a) if d < self.v * self.v / a else d / self.v + self.v / a
        if random.random() < self.a["stuck_chance"]:
            seconds += self.a["stuck_extra"]
        self.t += seconds + self.a["settle"]

    def hold(self, seconds):
        self.t += seconds

    def launch(self, side, fixed_seconds=None, offset=True):
        a = self.a
        self.t += random.uniform(*(a["first_spin_up"] if self.launches == 0 else a["spin_up"]))
        if offset:
            self.t += a["offset_turn"]
        self.launches += 1
        opened = self.t
        if fixed_seconds is not None:
            self.t += fixed_seconds
        elif random.random() < a["jam_chance"]:
            self.t += a["jam_seconds"]
        else:
            self.t += random.uniform(*a["empty_seconds"])
        if opened + a["launch_needs"] > a["auto_seconds"]:
            self.late += 1
            return
        if self.balls == 0:
            self.empty += 1
            return
        left = sum(random.random() < a["ball_leave_chance"] for _ in range(self.balls))
        self.balls -= left
        if self.side_up(opened) == side:
            scored = sum(random.random() < a["ball_score_chance"] for _ in range(left))
            self.scored += scored
            self.good += scored > 0
            if random.random() < a["tip_by_scored"][min(scored, 3)]:
                self.side_up(self.t)
                self.up = other(side)
                self.tips += 1
                self._plan_partner(self.t)
        else:
            self.wasted += 1
            self.balls_wasted += left

    def pick(self, count):
        """A pickup: each ball comes in with pickup_chance, up to what the robot holds."""
        got = sum(random.random() < self.a["pickup_chance"] for _ in range(count))
        self.balls = min(self.a["capacity"], self.balls + got)

    def looks(self, until, poll, chance):
        """Look every `poll` s until `until`. Returns (time, side seen) or (until, None)."""
        t = self.t
        while t <= until:
            up = self.side_up(t)
            r = random.random()
            if r < chance:
                return t, up
            if r < chance + self.a["false_chance"]:
                return t, other(up)
            t += poll
        return until, None

    def wait_for(self, side, until, poll=0.1, need_away=False):
        """WAIT_FOR_..._SIDE_UP: True when `side` was seen up before `until`."""
        until = max(until, self.t + 1.25)
        away = not need_away
        while self.t <= until:
            t, seen = self.looks(self.t, poll, self.a["see_chance"])
            if not away:
                away = seen == other(side)
            elif seen == side:
                return True
            self.t += poll
        self.t = until
        return False

    def wait_tip(self, seconds):
        t, seen = self.looks(self.t + seconds, 0.1, self.a["see_chance"])
        self.t = t
        return seen

    def check(self):
        t, seen = self.looks(self.t + 1.25, 0.03, self.a["see_chance_loop"])
        self.t = t
        return seen

    def look_before(self, side):
        """LOOK_BEFORE_..._LAUNCH: True = launch, False = skip."""
        end, other_seen = self.t + 0.5, False
        while self.t <= end:
            t, seen = self.looks(self.t, 0.1, self.a["see_chance"])
            if seen == side:
                return True
            other_seen = other_seen or seen == other(side)
            self.t += 0.1
        self.t = end
        if other_seen:
            self.skipped += 1
        return not other_seen

    def flower(self):
        self.t += random.uniform(*self.a["flower_seconds"])
        if random.random() < self.a["flower_retry_chance"]:
            self.t += random.uniform(*self.a["flower_seconds"])
        self.pick(self.a["flower_balls"])

    def park(self):
        self.parked = self.t <= self.a["auto_seconds"]


# ---- the autos, step for step like the Java lists -------------------------------------------
def auto_f(r):
    r.drive(S_F, L3)
    r.wait_for(FLOWER, 6.0)
    r.launch(FLOWER)                               # LAUNCH_WHEN_TAG_SEEN: launches either way
    r.drive(L3, HF); r.flower(); r.drive(HF, L3)
    r.launch(FLOWER)
    r.drive(L3, HL); r.park()
    # WAIT_FOR_FED_FLOWER_SIDE_UP
    fed_at = r.t + random.uniform(*r.a["fed_after"]) + 1.0 if random.random() < r.a["fed_chance"] else 99
    r.t = min(max(r.t, fed_at), 23.0)
    if fed_at <= 23.0:
        r.balls = min(r.a["capacity"], r.balls + r.a["fed_balls"])
    go = r.wait_for(FLOWER, 23.0)
    if go:
        r.drive(HL, L3); r.launch(FLOWER, offset=False); r.drive(L3, HL); r.park()


def g_tail(r):
    r.park()
    r.t = max(r.t, 23.0)
    r.drive(HL, HN)
    if random.random() < r.a["fed_chance"]:
        r.balls = min(r.a["capacity"], r.balls + r.a["fed_balls"])
    if r.check() == FLOWER:
        r.drive(HN, L3); r.launch(FLOWER); r.drive(L3, HL); r.park()


def auto_g(r):
    r.drive(S_G, L1); r.launch(GARDEN)
    r.drive(L1, GF); r.drive(GF, GFI); r.hold(1.0); r.pick(r.a["flower_balls"]); r.drive(GFI, TD)
    seen = r.wait_tip(3.0)
    if seen == FLOWER:
        r.drive(TD, FL2); r.launch(FLOWER, fixed_seconds=2.0)
        r.drive(FL2, HFG); r.flower(); r.drive(HFG, L3); r.launch(FLOWER); r.drive(L3, HL)
    elif seen == GARDEN:
        r.drive(TD, GL2); r.launch(GARDEN)
        r.drive(GL2, TS); r.drive(TS, TE); r.drive(TE, HFG); r.flower()
        r.drive(HFG, L3); r.launch(FLOWER); r.drive(L3, HL)
    else:
        r.drive(TD, GL2); r.launch(GARDEN); r.drive(GL2, HL)
    g_tail(r)


def h_common(r, timeout):
    r.drive(S_G, L1); r.launch(GARDEN)
    r.drive(L1, TURN); r.drive(TURN, RU); r.drive(RU, CO); r.pick(r.a["garden_row"]); r.hold(0.5); r.drive(None, inches=38)
    if r.wait_for(GARDEN, 21.5, poll=0.05, need_away=True):
        r.launch(GARDEN)
        r.drive(L1, GF); r.drive(GF, GFI); r.hold(1.0); r.pick(r.a["flower_balls"]); r.drive(GFI, TD); r.drive(TD, L1)
        if r.look_before(GARDEN):
            r.launch(GARDEN)
        r.drive(L1, HR)
    else:
        timeout(r)
    r.park()


def auto_h(r):
    def timeout(r):
        r.drive(L1, TS); r.drive(TS, TE); r.drive(TE, FL2)
        if r.look_before(FLOWER):
            r.launch(FLOWER)
        r.drive(FL2, HR)
    h_common(r, timeout)


def auto_h_outer(r):
    def timeout(r):
        r.drive(L1, LANE); r.drive(LANE, L3)
        if r.look_before(FLOWER):
            r.launch(FLOWER)
        r.drive(L3, HR)
    h_common(r, timeout)


def auto_gold(r):
    r.drive(S_G, GL2); r.launch(GARDEN)
    r.drive(GL2, RU); r.drive(RU, CO); r.pick(r.a["garden_row"]); r.hold(0.5); r.drive(None, inches=118)
    if r.look_before(FLOWER):
        r.launch(FLOWER)
    r.drive(L3, GF); r.drive(GF, GFI); r.hold(1.0); r.pick(r.a["flower_balls"]); r.drive(GFI, TD); r.drive(TD, GL2)
    if r.look_before(GARDEN):
        r.launch(GARDEN)
    r.drive(GL2, HL); r.drive(HL, HN); r.hold(1.5)
    if random.random() < r.a["fed_chance"]:
        r.balls = min(r.a["capacity"], r.balls + r.a["fed_balls"])
    r.park()                                       # Gold has no park: home with the nectar on board
    r.drive(HN, L3)
    while r.t < r.a["auto_seconds"]:               # the last step looks again until it may launch
        if r.look_before(FLOWER):
            r.launch(FLOWER, offset=False)
            break


AUTOS = [("F", auto_f, FLOWER, 3), ("G", auto_g, GARDEN, 4), ("H", auto_h, GARDEN, 3),
         ("H Outer Hive", auto_h_outer, GARDEN, 3), ("Gold", auto_gold, GARDEN, 4)]


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--runs", type=int, default=20000)
    parser.add_argument("--seed", type=int, default=23623)
    parser.add_argument("--set", action="append", default=[], metavar="NAME=VALUE",
                        help="change one number in ASSUMPTIONS, e.g. --set false_chance=0.001")
    args = parser.parse_args()
    random.seed(args.seed)
    for change in args.set:
        key, value = change.split("=")
        ASSUMPTIONS[key] = type(ASSUMPTIONS[key])(float(value))
        print("with %s = %s" % (key, value))
    print("%-13s %-13s %7s %7s %7s %7s %7s %8s %8s %7s %7s %7s" % (
        "auto", "partner", "good", "wasted", "skipped", "late", "tips", "0 good", "parked",
        "balls", "balls", "balls"))
    print("%-13s %-13s %7s %7s %7s %7s %7s %8s %8s %7s %7s %7s" % (
        "", "", "launch", "launch", "launch", "launch", "by us", "runs", "by 30 s",
        "scored", "wasted", "kept"))
    for name, auto, side, most in AUTOS:
        for partner_name, partner in PARTNERS.items():
            good = wasted = skipped = late = tips = zero = parked = 0
            scored = balls_wasted = kept = 0
            for _ in range(args.runs):
                r = Run(ASSUMPTIONS, partner, side)
                auto(r)
                good += r.good; wasted += r.wasted; skipped += r.skipped; late += r.late; tips += r.tips
                zero += r.good == 0
                scored += r.scored; balls_wasted += r.balls_wasted; kept += r.balls
                parked += r.parked
            n = float(args.runs)
            print("%-13s %-13s %7.2f %7.2f %7.2f %7.2f %7.2f %7.0f%% %7.0f%% %7.2f %7.2f %7.2f" % (
                name, partner_name, good / n, wasted / n, skipped / n, late / n, tips / n,
                100 * zero / n, 100 * parked / n, scored / n, balls_wasted / n, kept / n))
        print()
    print("good/wasted/skipped/late = launches per run: into the side that is up / into the side")
    print("that is down / skipped by a look / too close to the buzzer. Most launches a route has:")
    print(", ".join("%s %d" % (name, most) for name, _, _, most in AUTOS))


if __name__ == "__main__":
    main()
