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
    r.move(mug, r.inside(zone, margin=0.05), text=TEXT)
