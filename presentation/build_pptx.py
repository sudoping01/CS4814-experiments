"""Build presentation.pptx from slides/NN.png (full-bleed images) and put the two videos on the "Watch it run" slide.

  python build_pptx.py      (needs python-pptx)
"""
from pathlib import Path
from pptx import Presentation
from pptx.util import Inches, Pt
from pptx.dml.color import RGBColor

HERE = Path(__file__).resolve().parent
W, H = 20.0, 11.25
IMG_W, IMG_H = 2752, 1536            # size of the generated slide images
# Videos: slide number -> [(video, poster, screen box in image pixels (x, y, w, h), video size)]
VIDEOS = {12: [("videos/sim_wine_cabinet_sam3.mp4", "videos/sim_poster.png", (236, 568, 1051, 630), (1000, 640)),
               ("videos/real_capsule_mug_sam3.mp4", "videos/real_poster.png", (1465, 568, 1051, 630), (1280, 720))]}

slides = sorted(p for p in (HERE / "slides").glob("[0-9][0-9].png"))
prs = Presentation()
prs.slide_width, prs.slide_height = Inches(W), Inches(H)
for i, img in enumerate(slides, 1):
    s = prs.slides.add_slide(prs.slide_layouts[6])
    s.shapes.add_picture(str(img), 0, 0, Inches(W), Inches(H))
    for video, poster, (x, y, w, h), (vw, vh) in VIDEOS.get(i, []):
        sx, sy = W / IMG_W, H / IMG_H
        bw, bh = w * sx, h * sy                          # screen in inches
        k = min(bw / vw, bh / vh)                        # fit the video inside, keep its shape
        fw, fh = vw * k, vh * k
        s.shapes.add_movie(str(HERE / video), Inches(x * sx + (bw - fw) / 2), Inches(y * sy + (bh - fh) / 2),
                           Inches(fw), Inches(fh), poster_frame_image=str(HERE / poster), mime_type="video/mp4")
    if 1 < i < len(slides):
        tb = s.shapes.add_textbox(Inches(18.9), Inches(10.55), Inches(0.9), Inches(0.5))
        r = tb.text_frame.paragraphs[0].add_run()
        r.text, r.font.size, r.font.color.rgb = str(i), Pt(20), RGBColor(0x1c, 0x23, 0x4a)
prs.save(HERE / "presentation.pptx")
print(len(slides), "slides ->", HERE / "presentation.pptx")
