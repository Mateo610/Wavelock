# Face gallery: "go to Andy"

Enrol a person from a few photos. After that, "go to Andy" (voice, MCP, or `--goto andy` + **Options** on the pad) makes the drone turn until it finds *that* person, approach to 2 m, and hold.

```
person box ─► head region (top 40%), upscaled ─► YuNet face detector ─► SFace embedding (128 numbers)
                                                                              │ cosine similarity
                                         gallery: enrolled embeddings  ◄──────┘
   name only if: best ≥ 0.45  AND  beats the next person by ≥ 0.08  AND  2 agreeing frames (tracker)
```

Both models come with OpenCV (`cv2.FaceDetectorYN`, `cv2.FaceRecognizerSF`), so there's no extra dependency. They download once from the OpenCV Model Zoo (Apache-2.0) into `~/.cache/wavelock`.

## Privacy rules (enforced by the tool)

- **Consent first:** `enroll` refuses to run without `--consent`. Enrol only people who said yes, and get consent again before publishing any video of them.
- **No photos kept:** photos are read once. Only the embeddings (128 numbers per photo) are stored, in `~/.local/share/wavelock/faces/<name>.npy`. That's outside the repo, and `*.npy` is git-ignored anyway.
- **Forget someone:** `python -m ground.faces delete andy` removes everything stored for that person.
- **Unknown beats a wrong guess:** the match threshold (0.45) is stricter than OpenCV's published 0.363. Two lookalikes give *no* answer, because a false match sends the drone to the wrong person.

## Use it (Pablo)

```bash
uv sync --extra vision
# 3–10 photos of just that person: different angles, lighting, glasses on/off; face at least 80 px
uv run python -m ground.faces enroll matt ~/photos/matt*.jpg --consent
uv run python -m ground.faces list
uv run python -m ground.faces webcam            # live test: green box + name + score
uv run python -m ground.faces check test.jpg    # who does it think this is?
```

`enroll` warns if a photo looks unlike the others (wrong person, or a bad photo). It also skips photos with no face, more than one face, or a face that's too small.

Then fly: `uv run python -m ground.follow.live --url ... --goto matt`, and press **Options**.

**Try the webcam test first.** It's the first time the real models run (they can't download in the cloud workspace), and it shows the scores you get at different distances.

## How far away it can recognise someone

Face width in pixels at the image centre (a face is about 15 cm):

| Camera | 1 m | 1.5 m | 2 m | 3 m |
|---|---|---|---|---|
| Real WiFiLink, 160° fisheye, **720p** | 69 | 46 | 34 | 23 |
| Real WiFiLink, 160° fisheye, **1080p** | 103 | 69 | 52 | 34 |
| Gazebo, 103° pinhole, 720p | 76 | 51 | 38 | 25 |

SFace gets unreliable below about 40 px, so:
- **Stream 1080p for "go to".** Recognition then works out to about 2 m.
- Beyond that, the gallery answers "unknown". The drone keeps searching rather than guessing.

"Go to Andy" deals with this by **flying up to unknown people** to read their faces (to about 2 m). It moves on when someone turns out to be someone else. When a face only *might* be Andy, it **asks** ("Is this Andy?" on the dashboard, or yes/no by voice) instead of guessing. See [FOLLOW.md](FOLLOW.md).

"Face-match accuracy vs distance" is one of the project's metrics. Measure it with `faces webcam` at marked distances, then on drone footage.

## Tested

The real models can't download in the cloud workspace, so the tests use a stand-in engine that recognises people by a colour painted on their head region (`tests/test_faces.py`). It drives the real gallery maths, head cropping and upscaling, tracker votes, `goto_person` choosing the right person, and the CLI. Covered:
- strangers are rejected
- lookalikes give no answer
- deleting someone forgets them
- only numbers are stored
- the consent check
- the wrong-person-photo warning, including when an earlier photo was skipped (that was a bug, now fixed)
- a person keeps their name after turning away

## Gazebo note

All three Gazebo people share one animated mesh, so faces can't tell them apart in sim. `goto_person` is tested in SITL with the virtual camera's ground-truth names. Faces get tested on the webcam and real footage.
