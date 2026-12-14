# Code as policy: does segmentation (SAM 3) help?

Computer vision and image processing final project. A program written by a model (code as policy) does a
manipulation task; we measure task success **with SAM 3 segmentation and without it**, on two platforms:

| | Sim | Real arm |
|---|---|---|
| Robot | Franka in LIBERO-Pro (ASPIRE) | OpenArm (bimanual, torso ZED camera) |
| Brain (writes the program) | Gemini | Claude (programs in `real/tasks/`) |
| With SAM 3 | SAM 3 text-prompted masks | SAM 3 text-prompted masks + depth |
| Without SAM | Gemini points, region growing on depth and colour edges | classic CV: HSV colour thresholds, height above the table, connected components; tape found with a top-hat and contour holes |
| Judge | LIBERO's goal check | tracked object inside the tape square (SAM 3 reference before the run), a person can override |

Every episode lands in `episodes/<id>/`: `video.mp4`, `perception/*.jpg` (what the program saw), `program.py`,
`log.txt`, `result.json`.

## Benchmark page

```bash
~/workspace/aspire/local/start_services.sh   # SAM 3 :8114, PyRoki :8116
./start.sh                                   # http://127.0.0.1:8300/   (./stop.sh to stop)
```

From a laptop: `ssh -N -L 8300:127.0.0.1:8300 <user>@<spark>` (run on the laptop), then open http://127.0.0.1:8300/.
The page shows the success rate per platform and perception, runs sim episodes (one task or the whole benchmark,
N seeds, SAM 3 / no SAM / both) with the camera and perception live, and lists every episode with its video.

## Real arm

```bash
./py.sh -m real.run --task capsule_square --perception sam3      # or --perception classic
./py.sh -m real.run --task capsule_square --perception sam3 --dry   # perceive + record, post no step
```

Needs the live server :8010 and the planner (`skill_runner --execute`) from `~/workspace/robot-guide-3d`. The program
never drives the motors: `move()` posts a step to :8010, the planner plans it, and **a person approves it on the live
page with the e-stop at hand**. The planner reaches x < 0.55 m only, so the goal is put inside the square's near part.

---

# Earlier studies (sim only, CLI)

## Run it (detailed page: `./py.sh -m fp.server_full` on :8301)

Needs ASPIRE's local build in `~/workspace/aspire` (its `.venv-libero`) and its services (SAM 3 on :8114,
PyRoki on :8116): `~/workspace/aspire/local/start_services.sh`.
The model is Gemini (`FP_MODEL`, default `gemini-3.5-flash`). Its key is read from
`~/workspace/.secrets/gemini.env` (`GEMINI_API_KEY`) and never written to a run folder.

```bash
./start.sh                 # the live page on http://127.0.0.1:8300/ (./stop.sh to stop)
```

From a laptop: `ssh -N -L 8300:127.0.0.1:8300 <user>@<spark>`, then open http://127.0.0.1:8300/.

On the page: pick a scene, write the prompt (or use ASPIRE's own program), choose what the model sees, the
perception backend and the preprocessing chain, then **Run**. While it runs you see the scene and wrist cameras,
and every perception call drawn over the image perception actually received: masks, boxes, labels, scores. The
tabs show the program, each perception call (query, masks, score, time, PSNR), the log, the episode videos and
the experiments.

One episode from the command line:

```bash
./py.sh -m fp.episode --run-id try1 --task soup_basket --seed 1 --mode llm --llm-image marked --backend sam3 --pre noise:20
```

## Experiments

```bash
./py.sh -m fp.experiment --study preprocessing --seeds 1-5       # RQ1: 11 conditions x 6 tasks x 5 seeds
./py.sh -m fp.experiment --study sam_vs_nosam  --seeds 1-5       # RQ2: 3 backends x {clean, noise:40}
./py.sh -m fp.experiment --study llm_input     --seeds 1-3       # RQ3: model sees none / raw / marked
./py.sh -m fp.experiment --name custom --conditions "fixed/sam3/none,fixed/sam3/dark:0.3+clahe" --tasks soup_basket --seeds 1-10
```

A condition is `mode/backend/preprocessing[/llm_image]`. Episodes already done are skipped, so a stopped
experiment resumes. Each episode takes about 15-40 s; `--workers 2` runs two at once (SAM 3 is shared).
Output in `results/<name>/`:

- `runs.csv`: one row per episode;
- `summary.csv`: success rate with a 95% Wilson interval, perception calls and failures per episode, first-call
  mask score, segmentation time, PSNR of the processed image;
- `by_task.csv`, `success_rate.png`, `by_task.png`, `score_vs_psnr.png`.

`./py.sh -m fp.analyze results/<name>` redoes the summary and plots.

## How it works

| File | What it does |
|---|---|
| `fp/episode.py` | one episode: ASPIRE's `run_program` with three hooks (no change to ASPIRE's code): its SAM 3 client is replaced by the study's provider, its video writer also feeds the live view, and in model mode the program is written right after the scene is reset, from what the camera sees |
| `fp/perception.py` | the study's provider: preprocess, segment (SAM 3, model box + GrabCut, model point + region growing), log and draw each call |
| `fp/preprocess.py` | the image operations (OpenCV), chained with `+`, deterministic per seed; image statistics and PSNR |
| `fp/annotate.py` | masks, contours, boxes, labels and numbered marks over an image |
| `fp/llm.py` | Gemini: writing the program, pointing, boxes, listing the objects a task needs |
| `fp/server.py`, `web/index.html` | the live page |
| `fp/experiment.py`, `fp/analyze.py` | batch runs and statistics |
| `programs/` | ASPIRE's hand-written LIBERO programs (Apache-2.0, NVIDIA), the fixed-program baseline |
| `runs/<id>/` | per episode: `result.json`, `events.jsonl`, `program.py`, `perception/*.jpg`, ASPIRE's run folder (videos, trace) |

Only perception sees the processed image: the simulator, the robot and the recorded videos keep the raw render.
Depth is not processed.

## Things to know for the report

- The six tasks are the ones ASPIRE ships a program for. In fixed mode only perception changes, which isolates
  RQ1 and RQ2. In model mode the program itself also varies from run to run.
- The seed picks LIBERO's saved initial layout, so the same seed gives the same object positions. The `*_swap`
  suites of LIBERO-Pro also vary object textures, and those can differ between runs of the same seed.
- The no-SAM backends also use the model, as the detector, so RQ2 compares segmentation methods given a
  language-grounded location, not "vision against no vision".
- Model calls cost tokens: RQ3 and the no-SAM backends call Gemini for every episode or perception call.
- Model-written programs run inside ASPIRE's restricted executor (an allowlist of API functions, no imports),
  in simulation only.
