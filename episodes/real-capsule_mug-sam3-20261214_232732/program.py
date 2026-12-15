"""Put the orange capsule in the white mug (standing in the taped square).  (Written by Claude; the same program runs with either perception.)"""
TEXT = "Put the orange capsule in the white mug (standing in the taped square)"
CAPSULE = dict(query="orange coffee capsule", colour="orange", max_cm=6)
MUG = dict(query="white mug", colour="white", min_cm=5, max_cm=14)
OBJECT = CAPSULE                     # judged at the end: see check()
ZONE = None


def run(r):
    cap, mug = r.find(**CAPSULE), r.find(**MUG)
    if cap is None or mug is None:
        r.say("cannot see the capsule or the mug: stop")
        return
    r.move(cap, mug.pos, text=TEXT, on=mug)       # dropped in at the rim's height


def judge(P, fr):
    """Success: the mug is seen, and the capsule is not seen on the table away from it (in the mug, it is hidden or
    within the mug's rim). Judged by SAM 3 for both conditions."""
    import math
    mug = P.find_sam3(fr, MUG["query"])
    if mug is None:
        return False, "mug not found after the run"
    cap = P.find_sam3(fr, CAPSULE["query"])
    if cap is None:
        return True, "capsule not seen on the table (in the mug)"
    d = math.hypot(cap.pos[0] - mug.pos[0], cap.pos[1] - mug.pos[1])
    return d < 0.04, f"capsule seen {100 * d:.0f} cm from the mug's centre"
