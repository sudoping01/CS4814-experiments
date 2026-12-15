"""Put the blue cup inside the taped square.  (Written by Claude; the same program runs with either perception.)
The "blue cup" is a dark navy tumbler, about 15 cm high: SAM 3 knows it best as "black cup" (0.91 vs 0.03-0.16 for
"dark blue cup", "navy travel mug"), and the classic pipeline finds it with its dark-colour threshold."""
TEXT = "Put the blue cup inside the taped square"
OBJECT = dict(query="black cup", colour="black", min_cm=5, max_cm=14)
ZONE = dict(query="square of masking tape on the table", tape=True)


def run(r):
    cup = r.find(**OBJECT)
    zone = r.find(**ZONE)
    if cup is None or zone is None:
        r.say("cannot see the cup or the square: stop")
        return
    if r.contains(zone, cup.pos, margin=0.02):
        r.say("the cup is already inside the square")
        return
    x_near = zone.pos[0] - zone.size[0] / 2
    for dx in (0.025, 0.04, 0.05):
        for dy in (0.0, -0.04, 0.04):
            x, y = x_near + dx, zone.pos[1] + dy
            r.say(f"try to put the cup at ({x:.3f}, {y:.3f})")
            if r.move(cup, [x, y, zone.pos[2]], text=TEXT):
                return
            if r.steps and r.steps[-1]["status"] != "refused":
                r.say(f"stop: step {r.steps[-1]['status']}")
                return
