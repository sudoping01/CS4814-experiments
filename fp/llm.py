"""The model: Gemini over its REST API (the same model family CaP-X uses).

Three uses:
- write_program: task instruction (+ optional image, raw or SAM-3 annotated) -> an ASPIRE program;
- point / box: "where is <object>" on an image, the perception backend without SAM.
The key comes from ~/workspace/.secrets/gemini.env (GEMINI_API_KEY) or the environment; it is
never printed or written to a run folder.
"""

from __future__ import annotations

import base64
import json
import os
import re
import time

import numpy as np
import requests

from .common import ASPIRE, PROGRAMS, SECRETS, jpeg, load_env_file

MODEL = os.environ.get("FP_MODEL", "gemini-3.5-flash")
URL = "https://generativelanguage.googleapis.com/v1beta/models/{model}:generateContent"


def _key() -> str:
    k = os.environ.get("GEMINI_API_KEY") or load_env_file(SECRETS / "gemini.env").get("GEMINI_API_KEY")
    if not k:
        raise RuntimeError("no GEMINI_API_KEY (environment or ~/workspace/.secrets/gemini.env)")
    return k


def _img_part(rgb: np.ndarray) -> dict:
    return {"inline_data": {"mime_type": "image/jpeg", "data": base64.b64encode(jpeg(rgb, 90)).decode()}}


def generate(parts: list, system: str | None = None, model: str | None = None, as_json: bool = False,
             temperature: float = 0.2, retries: int = 3) -> tuple[str, dict]:
    """Returns (text, usage). parts: str or RGB arrays."""
    body = {"contents": [{"role": "user", "parts": [p if isinstance(p, dict) else
                                                     _img_part(p) if isinstance(p, np.ndarray) else {"text": str(p)}
                                                     for p in parts]}],
            "generationConfig": {"temperature": temperature}}
    if system:
        body["systemInstruction"] = {"parts": [{"text": system}]}
    if as_json:
        body["generationConfig"]["responseMimeType"] = "application/json"
    last = None
    for attempt in range(retries):
        try:
            r = requests.post(URL.format(model=model or MODEL), json=body, timeout=180,
                              headers={"x-goog-api-key": _key()})
            if r.status_code in (429, 500, 503) and attempt + 1 < retries:
                time.sleep(4 * (attempt + 1))
                continue
            if r.status_code != 200:
                raise RuntimeError(f"Gemini HTTP {r.status_code}: {r.text[:300]}")
            j = r.json()
            cand = (j.get("candidates") or [{}])[0]
            text = "".join(p.get("text", "") for p in cand.get("content", {}).get("parts", []) if not p.get("thought"))
            return text, j.get("usageMetadata", {})
        except requests.RequestException as e:
            last = e
            time.sleep(3)
    raise RuntimeError(f"Gemini request failed: {last}")


# ---------------- perception without SAM ----------------

def _parse_json(text: str):
    m = re.search(r"[\[{].*[\]}]", text, re.S)
    return json.loads(m.group(0) if m else text)


def _field(text: str, key: str):
    """The model sometimes answers {"key": v}, [{"key": v}, ...] or the bare value v."""
    j = _parse_json(text)
    if isinstance(j, list) and j and isinstance(j[0], dict):
        j = j[0]
    if isinstance(j, dict):
        return j.get(key)
    return j if isinstance(j, list) and j and all(isinstance(v, (int, float)) for v in j) else None


def point(rgb: np.ndarray, query: str) -> tuple[list[float] | None, dict]:
    """The pixel (x, y) of `query` on the image, or None if the model says it is not there."""
    h, w = rgb.shape[:2]
    text, usage = generate(
        [rgb, f'Point at "{query}" in this image: the middle of the object\'s visible surface. Answer JSON '
              '{"point": [y, x]} with coordinates normalised to 0-1000, or {"point": null} if it is not visible.'],
        as_json=True, temperature=0.0)
    p = _field(text, "point")
    if not p:
        return None, usage
    return [float(p[1]) / 1000 * w, float(p[0]) / 1000 * h], usage


def box(rgb: np.ndarray, query: str) -> tuple[list[float] | None, dict]:
    """[x0, y0, x1, y1] in pixels around `query`, or None."""
    h, w = rgb.shape[:2]
    text, usage = generate(
        [rgb, f'Detect "{query}" in this image. Answer JSON {{"box_2d": [ymin, xmin, ymax, xmax]}} normalised '
              'to 0-1000, tight around the object, or {"box_2d": null} if it is not visible.'],
        as_json=True, temperature=0.0)
    b = _field(text, "box_2d")
    if not b or len(b) != 4:
        return None, usage
    return [b[1] / 1000 * w, b[0] / 1000 * h, b[3] / 1000 * w, b[2] / 1000 * h], usage


def objects_in_task(instruction: str) -> list[str]:
    """Noun phrases the program will need to find (for set-of-mark annotation)."""
    text, _ = generate([f'Task for a robot arm: "{instruction}". List the physical objects (and object parts, '
                        'e.g. a drawer handle) the robot must find in the camera image to do it, as short noun '
                        'phrases for an open-vocabulary detector. JSON: {"objects": ["...", ...]}'],
                       as_json=True, temperature=0.0)
    return [str(o) for o in _parse_json(text).get("objects", [])][:6]


# ---------------- writing the program ----------------

def _api_reference() -> str:
    doc = (ASPIRE / "docs/api-reference.md").read_text()
    return doc[:16000]


SYSTEM = """You write Python programs that control a simulated Franka Panda arm in LIBERO through the ASPIRE
code-as-policy API. The program runs as a script: the API functions are already in scope (no imports
needed, imports are restricted), and it must finish the task by itself. Perception goes through
localize_object(query, camera_name="agentview") or segment_text(camera, text) (open-vocabulary
segmentation, then depth back-projection to a 3D point cloud in the robot base frame). Use top-down grasps
unless the task needs otherwise, approach from above (pre-grasp ~0.15-0.2 m higher), close the gripper,
lift before moving, and check each result's .ok before the next step. After each step print one short line
with its outcome (e.g. print("grasp:", res.ok, res.error)) so a failure can be traced. Units: metres, quaternions wxyz.
move_to_pose needs room to converge: max_steps 300-450 and tolerance 0.02-0.03 (fewer steps time out). Take grasp
heights from the object's point cloud (e.g. near its top minus ~2.5 cm), not from its centre; lift in a few short
steps. The scene's objects may look different from their names (other colours or textures): look at the image.
Answer with ONE ```python code block and nothing else."""


def sandbox_rules() -> str:
    """ASPIRE's executor rules (cap_harness.runtime), stated to the model so its code is not refused."""
    try:
        from cap_harness import runtime as rt

        builtins = ", ".join(sorted(k for k in rt._SAFE_BUILTINS if not k.startswith("_")))
        imports = ", ".join(sorted(rt.ALLOWED_IMPORTS))
        banned = ", ".join(sorted(rt._SENSITIVE_KEYS))
    except Exception:
        builtins, imports, banned = "abs, all, any, bool, dict, enumerate, float, int, len, list, max, min, print, " \
            "range, reversed, round, set, sorted, str, sum, tuple, zip", "math", "success, reward, qpos"
    return (f"Sandbox rules (code that breaks them is refused or crashes): the only built-ins are {builtins}; "
            f"no getattr, hasattr, isinstance, type, open or exec. The only import is "
            f"`import {imports}`. No names or attributes starting with _; no class, with, global, async or del. "
            f"Do not use these words in names or attributes: {banned}. Read result fields directly (res.ok, res.error).")


def write_program(instruction: str, image: np.ndarray | None = None, image_kind: str = "none",
                  marks: list[str] | None = None, example_file: str = "object_swap_seed1.py") -> tuple[str, dict, str]:
    """Returns (code, usage, the prompt text without the API reference). image_kind: none | raw | marked."""
    example = (PROGRAMS / example_file).read_text()
    parts: list = [f"API reference:\n{_api_reference()}\n\nAn example program for a different task:\n```python\n"
                   f"{example}\n```\n"]
    prompt = f'Task: "{instruction}".\n'
    if image is not None and image_kind == "raw":
        prompt += "This is the agentview camera image of the scene at the start.\n"
        parts.append(image)
    elif image is not None and image_kind == "marked":
        prompt += ("This is the agentview camera image at the start, annotated by SAM 3: each numbered region is a "
                   "detected object. " + "; ".join(f"{i + 1} = {m}" for i, m in enumerate(marks or [])) +
                   ". Use these names as localize_object queries.\n")
        parts.append(image)
    prompt += "Write the program."
    parts.append(prompt)
    system = SYSTEM + "\n" + sandbox_rules()
    text, usage = generate(parts, system=system)
    code = _code(text)
    err = check_program(code)
    if err:                                    # one repair round, like a compiler error fed back to the model
        text2, usage2 = generate(parts + [f"Your program:\n```python\n{code}```\nwas rejected before running: {err}\n"
                                          "Answer with the corrected program, ONE ```python code block."], system=system)
        code = _code(text2)
        usage = {k: (usage.get(k) or 0) + (usage2.get(k) or 0) for k in set(usage) | set(usage2)
                 if isinstance(usage.get(k, 0), (int, float)) and isinstance(usage2.get(k, 0), (int, float))}
        usage["repaired"] = err
    return code, usage, prompt


def _code(text: str) -> str:
    m = re.search(r"```(?:python)?\s*\n(.*?)```", text, re.S)
    return (m.group(1) if m else text).strip() + "\n"


def check_program(code: str) -> str | None:
    """ASPIRE's own static check (syntax, forbidden nodes and names), run before the episode."""
    import ast
    try:
        from cap_harness.runtime import _ProgramValidator
        tree = ast.parse(code, mode="exec")
        _ProgramValidator().visit(tree)
        compile(tree, "<generated-program>", "exec")
    except (SyntaxError, ValueError) as e:
        return f"{type(e).__name__}: {e}"
    except ImportError:
        return None
    return None
