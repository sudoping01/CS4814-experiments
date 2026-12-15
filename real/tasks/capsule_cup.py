"""Put the orange capsule in the black cup.  (Written by Claude; the same program runs with either perception.)"""
TEXT = "Put the orange capsule in the black cup"
CAPSULE = dict(query="orange coffee capsule", colour="orange", max_cm=6)
CUP = dict(query="black cup", colour="black", min_cm=5, max_cm=14)
OBJECT = CAPSULE                     # judged at the end: see check()
ZONE = None


def run(r):
    cap, cup = r.find(**CAPSULE), r.find(**CUP)
    if cap is None or cup is None:
        r.say("cannot see the capsule or the cup: stop")
        return
    r.move(cap, cup.pos, text=TEXT, on=cup)       # dropped in at the rim's height


def judge(P, fr):
    """Success: the cup is seen, and the capsule is not seen on the table away from it (in the cup, it is hidden or
    within the cup's rim). Judged by SAM 3 for both conditions."""
    import math
    cup = P.find_sam3(fr, CUP["query"])
    if cup is None:
        return False, "cup not found after the run"
    cap = P.find_sam3(fr, CAPSULE["query"])
    if cap is None:
        return True, "capsule not seen on the table (in the cup)"
    d = math.hypot(cap.pos[0] - cup.pos[0], cap.pos[1] - cup.pos[1])
    return d < 0.04, f"capsule seen {100 * d:.0f} cm from the cup's centre"
