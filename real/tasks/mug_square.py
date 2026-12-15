"""Put the white mug inside the taped square.  (Written by Claude; the same program runs with either perception.)
Harder for classic perception: the white mug and the white box have the same colour."""
TEXT = "Put the white mug inside the taped square"
OBJECT = dict(query="white mug", colour="white", min_cm=5, max_cm=14)
ZONE = dict(query="square of masking tape on the table", tape=True)


def run(r):
    mug = r.find(**OBJECT)
    zone = r.find(**ZONE)
    if mug is None or zone is None:
        r.say("cannot see the mug or the square: stop")
        return
    if r.contains(zone, mug.pos, margin=0.02):
        r.say("the mug is already inside the square")
        return
    # Spots inside the square, nearest to the robot first (the arms reach x ~0.53 best). Keep the mug's centre
    # at least 2.5 cm inside the square. If the planner refuses one spot, try the next.
    x_near = zone.pos[0] - zone.size[0] / 2
    spots = [(x_near + dx, zone.pos[1] + dy) for dx in (0.025, 0.04, 0.05) for dy in (0.0, 0.04, -0.04)]
    for x, y in spots:
        r.say(f"try to put the mug at ({x:.3f}, {y:.3f})")
        if r.move(mug, [x, y, zone.pos[2]], text=TEXT):
            return
        if r.steps and r.steps[-1]["status"] != "refused":
            r.say(f"stop: step {r.steps[-1]['status']}")   # rejected by the person, cancelled or failed: do not retry
            return
