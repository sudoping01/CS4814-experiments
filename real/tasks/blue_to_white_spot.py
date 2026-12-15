"""Put the blue cup where the white mug was (inside the square).  (Written by Claude.)
The "blue cup" is the dark navy tumbler: "black cup" for SAM 3, the dark threshold for the classic pipeline."""
from ._spot import make
TEXT = "Put the blue cup where the white mug was"
OBJECT = dict(query="black cup", colour="black", min_cm=5, max_cm=14)
ZONE = None
run, judge = make(OBJECT, "white_start", TEXT)
