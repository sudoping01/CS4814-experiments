"""Generate the slide images with Gemini (gemini-3-pro-image), in the hand-drawn sketchnote style of style/*.png.

  ../py.sh presentation/make_slides.py [slide numbers...]      (key: GEMINI_API_KEY in ../.env, never printed)

Each slide is described in slides.json: {"n": 1, "title": ..., "prompt": ..., "inputs": [optional image paths]}.
Output: slides/NN.png (one file per slide; the newest attempt also kept as slides/NN_vK.png).
"""
import base64, json, os, sys, time, urllib.request
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
MODEL = os.environ.get("SLIDE_MODEL", "gemini-3-pro-image")


def key():
    for line in (ROOT / ".env").read_text().splitlines():
        if line.startswith("GEMINI_API_KEY="):
            return line.split("=", 1)[1].strip().strip('"')
    raise SystemExit("GEMINI_API_KEY missing in .env")


STYLE = ("Make ONE presentation slide, 16:9, as a single finished image. Style: exactly like the two reference slides: "
         "hand-drawn sketchnote on a warm off-white paper background, thin dark-navy ink outlines, a casual "
         "handwritten-style font, soft pastel watercolor highlights (butter yellow, sky blue, mint green, lilac, "
         "peach), rounded pastel boxes, small cute doodle icons and robots, little ink tick marks around titles, "
         "clean generous layout, everything legible. Spell every word exactly as given, no extra text, no "
         "watermark, no page number. Do not copy the reference slides' content, only their style.\n\n")


def part_img(p):
    p = Path(p)
    mime = "image/png" if p.suffix == ".png" else "image/jpeg"
    return {"inline_data": {"mime_type": mime, "data": base64.b64encode(p.read_bytes()).decode()}}


def generate(slide, k):
    parts = [part_img(p) for p in sorted((HERE / "style").glob("*.png"))]
    for p in slide.get("inputs", []):
        parts.append(part_img(HERE / p))
    parts.append({"text": STYLE + slide["prompt"]})
    body = {"contents": [{"role": "user", "parts": parts}],
            "generationConfig": {"responseModalities": ["IMAGE"],
                                 "imageConfig": {"aspectRatio": "16:9", "imageSize": "2K"}}}
    req = urllib.request.Request(
        f"https://generativelanguage.googleapis.com/v1beta/models/{MODEL}:generateContent",
        json.dumps(body).encode(), {"Content-Type": "application/json", "x-goog-api-key": k})
    out = json.loads(urllib.request.urlopen(req, timeout=300).read())
    for c in out.get("candidates", []):
        for p in c.get("content", {}).get("parts", []):
            if "inlineData" in p:
                return base64.b64decode(p["inlineData"]["data"])
    raise RuntimeError(json.dumps(out)[:500])


def main():
    slides = json.loads((HERE / "slides.json").read_text())
    want = {int(x) for x in sys.argv[1:]}
    k = key()
    (HERE / "slides").mkdir(exist_ok=True)
    for s in slides:
        if want and s["n"] not in want:
            continue
        for attempt in range(3):
            try:
                t = time.time()
                img = generate(s, k)
                break
            except Exception as e:
                print(f"slide {s['n']}: {type(e).__name__}: {str(e)[:200]}", flush=True)
                time.sleep(5)
        else:
            continue
        v = len(list((HERE / "slides").glob(f"{s['n']:02d}_v*.png"))) + 1
        (HERE / "slides" / f"{s['n']:02d}_v{v}.png").write_bytes(img)
        (HERE / "slides" / f"{s['n']:02d}.png").write_bytes(img)
        print(f"slide {s['n']} v{v}: {time.time() - t:.0f} s", flush=True)


if __name__ == "__main__":
    main()
