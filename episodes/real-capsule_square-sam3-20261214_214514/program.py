"""Put the orange capsule inside the taped square.  (Written by Claude; the same program runs with either perception.)"""
TEXT = "Put the orange capsule inside the taped square"
OBJECT = dict(query="orange coffee capsule", colour="orange", max_cm=6)
ZONE = dict(query="square of masking tape on the table", tape=True)


def run(r):
    cap = r.find(**OBJECT)
    zone = r.find(**ZONE)
    if cap is None or zone is None:
        r.say("cannot see the capsule or the square: stop")
        return
    if r.contains(zone, cap.pos, margin=0.01):
        r.say("the capsule is already inside the square")
        return
    goal = r.inside(zone)
    r.say(f"goal ({goal[0]:.3f}, {goal[1]:.3f}) inside the square")
    r.move(cap, goal, text=TEXT)
