# Code as policy: the impact of perception and image preprocessing

Computer vision and image processing final project. A language model writes robot programs (code as policy,
NVIDIA's [ASPIRE](https://research.nvidia.com/labs/gear/aspire/)), and they run on a simulated Franka arm in
LIBERO-Pro. The project measures how the vision side changes task success:

- **RQ1, preprocessing:** how image degradations (noise, blur, low light, JPEG, low resolution) and classical
  enhancements (CLAHE, non-local means denoising, gamma, unsharp mask) change SAM 3 segmentation and task success.
- **RQ2, SAM 3 or not:** SAM 3 text-prompted segmentation against two pipelines without SAM: the model draws a
  box and GrabCut segments it, or the model points and region growing on depth and colour edges grows the mask.
- **RQ3, what the model sees:** the model writes the program from the text only, from the camera image, or from
  the image annotated by SAM 3 (numbered masks, set-of-mark prompting).

Everything runs in simulation. Nothing here talks to the real robot.

## Run it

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
