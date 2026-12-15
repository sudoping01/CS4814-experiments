"""Put the white mug where the blue cup was (the blue cup's starting spot).  (Written by Claude.)"""
from ._spot import make
TEXT = "Put the white mug where the blue cup was"
OBJECT = dict(query="white mug", colour="white", min_cm=5, max_cm=14)
ZONE = None
run, judge = make(OBJECT, "blue_start", TEXT)
