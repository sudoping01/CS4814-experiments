<h1 align="center">
    Giving Code-as-Policy Robots Better Eyes
</h1>
<p align="center">
    <em>Does SAM 3 make a code-as-policy robot succeed more often than classical image processing?</em>
</p>
<p align="center">
    <a href="#the-question">Question</a> •
    <a href="#results">Results</a> •
    <a href="#whats-in-the-repo">Repo</a> •
    <a href="#episodes">Episodes</a> •
    <a href="#running-it">Running it</a> •
    <a href="#limitations">Limitations</a> •
    <a href="#references">References</a>
</p>

<p align="center">
    Seydou DIALLO · Computer Vision and Image Processing, final project · DAUST · Professor: Dr. Guindo · December 2026
</p>

---

## The question

In *code as policy*, a language model reads an instruction ("put the orange capsule inside the taped square"),
writes a short program, and the robot runs it. The program calls functions like `find("orange capsule")`, and
each of those calls hides a computer vision pipeline. If the robot sees the wrong thing, a correct program still fails.

So we kept the program side the same and changed only the eyes:

| Pipeline | How it finds an object |
|----------|------------------------|
| **SAM 3** | Text prompt → instance masks with a score, then depth → 3D position |
| **Classical CV** | Colour thresholds (HSV), height above the table, edges, region growing, morphology, connected components; the taped square with a top-hat and contour holes |

We ran it on two robots:

| | Simulation | Real robot |
|---|---|---|
| Robot | Franka in LIBERO-Pro, through NVIDIA's ASPIRE | OpenArm (two arms), ZED Mini camera on the torso |
| Who writes the program | Gemini | Claude |
| Pipeline without SAM | Gemini points at the object, region growing on depth and colour edges | Classical CV only, parameters written in the program |
| Judge | The simulator's goal check | Is the object where it should be? (checked on the video too) |

> [!NOTE]
> On the real robot the program never drives the motors. `move()` sends a step to the robot's server, and a
> motion planner turns it into a pick and place checked for collisions before it runs.

---

## Results

The full write-up is in [`report/main.pdf`](report/main.pdf) and the slides in
[`presentation/presentation.pptx`](presentation/presentation.pptx).

### Simulation

| | SAM 3 | Without SAM |
|---|---|---|
| Gemini writes the program (6 tasks × 3 seeds) | 3/18 | 2/18 |
| ASPIRE's hand-written programs (only perception changes) | 6/18 | 6/18 |
| Time per perception call | 1.8 s | 4.9 s |

No perception call failed in either condition. Every failure happened during motion: unreachable poses, grasps
closing next to the object. With hand-written programs, both pipelines had the same outcome on every task.
In these simple scenes, the program decides success, not the eyes.

### Real robot

9 pairs of episodes on 5 tasks. In each pair the classical pipeline ran first, then SAM 3, on the same scene.

| Task | Classical | SAM 3 |
|------|-----------|-------|
| Cup into square (2 pairs) | 0/2 | 2/2 |
| Capsule into dark cup | 1/1 | 1/1 |
| Capsule into white mug | 0/1 | 1/1 |
| Capsule into mug, then mug into square (2 pairs) | 0/2 | 0/2 |
| Capsule into square (3 pairs) | 0/3 | 0/3 |
| **Found the right objects** | **1/9** | **9/9** (Fisher p = 0.0004) |
| **Task completed** | **1/9** | **4/9** (Fisher p = 0.29) |

The perception gap is clear. The classical pipeline lost the faint tape square under the room's light, and it
can't tell one white object from another: asked for "the white mug", it picked another white object 0.8 m away.
For saturated objects (the orange capsule, the dark cup) it was as precise as SAM 3.

The task gap is not significant with 9 episodes. Every SAM 3 failure came after perception: an object out of
reach, a grasp that missed, a two-arm handoff that dropped the mug.

> [!TIP]
> The short version: better eyes pay off when the scene is hard (similar objects, occlusion) **and** the
> program can actually carry out the motion. In easy scenes any pipeline is enough.

---

## What's in the repo

| Path | What it is |
|------|------------|
| `report/` | The report: `main.tex` (LaTeX, compiles on Overleaf), `main.pdf`, figures, bibliography |
| `presentation/` | The slides (`presentation.pptx`, slide images, the two videos played on slide 12) |
| `episodes/` | Every recorded episode, sim and real (see below) |
| `fp/` | Simulation side: one episode, perception backends, image preprocessing, Gemini calls, experiments, the web page |
| `real/` | Real-robot side: perception (`perceive.py`), the robot client (`robot.py`), the episode runner (`run.py`) |
| `real/tasks/` | The programs Claude wrote for the real robot, one file per task |
| `programs/` | ASPIRE's hand-written LIBERO programs (Apache-2.0, NVIDIA), used as the fixed-program baseline |
| `results/` | Batch results for the fixed-program experiment (`fixed_sam_vs_nosam`) and an early smoke test |
| `runs/` | Raw ASPIRE run folders behind the sim episodes (traces, keyframes, videos) |
| `web/` | The benchmark page |

---

## Episodes

Each episode has its own folder, `episodes/<platform>-<task>-<perception>-<date>/`:

| File | Contents |
|------|----------|
| `video.mp4` | The camera during the episode (on the real robot, with the latest perception call in a corner) |
| `perception/*.jpg` | Each perception call drawn over the image it received: masks, boxes, scores |
| `program.py` | The program that ran |
| `log.txt` | What happened, step by step |
| `result.json` | Task, perception, success, failure reason, timings |

Good ones to watch:
- `sim-wine_cabinet-sam3-s1-*`: Gemini's program puts the wine bottle on the cabinet.
- `real-capsule_mug-sam3-*`: the left arm drops the capsule into the white mug.
- `real-capsule_mug-classic-*`: the classical pipeline picks the wrong white object.

---

## Running it

> [!IMPORTANT]
> This depends on things outside the repo: a local build of NVIDIA's ASPIRE with LIBERO-Pro and its SAM 3 and
> PyRoki services for the simulation, and the lab's robot server and motion planner for the real arm.
> The Gemini API key goes in `.env` as `GEMINI_API_KEY` (never commit it).

### Benchmark page

```bash
./start.sh        # http://127.0.0.1:8300/    (./stop.sh to stop)
```

The page shows success rates per platform and pipeline, runs simulated episodes with the camera and perception
live, and lists every episode with its video.

### One simulated episode

```bash
./py.sh -m fp.episode --run-id try1 --task soup_basket --seed 1 --mode llm --backend sam3
```

`--mode fixed` runs ASPIRE's hand-written program instead of asking Gemini for one.

### Batch experiments

```bash
./py.sh -m fp.experiment --study sam_vs_nosam --seeds 1-3
./py.sh -m fp.analyze results/<name>      # summary table and plots
```

Episodes already done are skipped, so a stopped experiment picks up where it left off.

### Real robot

```bash
./py.sh -m real.run --task capsule_mug --perception sam3        # or --perception classic
./py.sh -m real.run --task capsule_mug --perception sam3 --dry  # perceive and record, no motion
```

Tasks: `capsule_square`, `cup_square`, `capsule_cup`, `capsule_mug`, `capsule_mug_square` (and a few more in
`real/tasks/`). The arms only reach the near part of the table (about x < 0.55 m), so put objects within reach.

---

## Limitations

- **Few episodes.** 18 per condition in simulation, 9 per condition on the real robot. Only large differences show up.
- **Easy simulated scenes.** One well-separated target, so both pipelines see well enough. Clutter and look-alike
  objects are where the gap should appear.
- **Different baselines.** In simulation, the pipeline without SAM still uses Gemini to point; on the real robot
  it is classical processing only.
- **Real-robot design.** One table, one lighting condition, classical always ran first, objects placed by hand.
  Some early failures came from the setup or from our own code, not from the pipelines.
- **Judge.** The real-robot check uses SAM 3 as its reference. It's applied the same way to both pipelines, and
  we checked every verdict on the video.

---

## References

- Liang et al., [Code as Policies](https://arxiv.org/abs/2209.07753) (2022)
- Carion et al., [SAM 3: Segment Anything with Concepts](https://arxiv.org/abs/2511.16719) (2025)
- Lu et al., [ASPIRE: Agentic Skills Discovery for Robotics](https://arxiv.org/abs/2607.00272) (2026)
- Zhou et al., [LIBERO-PRO](https://arxiv.org/abs/2510.03827) (2025)
- Enactic, [OpenArm](https://openarm.dev)
- Gonzalez and Woods, *Digital Image Processing*, 4th ed. (2018)

The full bibliography is in the report.

---

<p align="center">
    DAUST · Computer Vision and Image Processing · 2026
</p>
