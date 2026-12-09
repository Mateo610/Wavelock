"""Face gallery + matcher + CLI, with a stand-in engine (the real YuNet/SFace models load on Pablo).

The stand-in 'recognises' people by the colour painted on their head region, so we can drive the real
gallery maths, the head-crop/upscale logic, the tracker's identity votes and goto_person end to end.
"""

import time

import numpy as np
import pytest

from ground.faces import FaceMatcher, Gallery, normalise_name
from ground.faces.engine import Face
from ground.follow import Detection, Perception, Tracker

COLOURS = {"andy": (40, 40, 220), "sam": (220, 40, 40), "jo": (40, 220, 40), "twin": (45, 40, 215)}


def emb_for(bgr) -> np.ndarray:
    """A stable 128-d 'face embedding' from a colour (similar colours -> similar vectors)."""
    rng = np.random.default_rng(0)
    basis = rng.normal(size=(3, 128)).astype(np.float32)
    v = (np.asarray(bgr, np.float32) / 255.0 - 0.5) @ basis
    return v / np.linalg.norm(v)


class StandInEngine:
    def __init__(self):
        self.detect_calls = 0

    def detect(self, img):
        self.detect_calls += 1
        h, w = img.shape[:2]
        if img.mean() < 5:                     # black = no face
            return []
        side = 0.5 * min(w, h)
        return [Face(box=((w - side) / 2, (h - side) / 2, side, side), score=0.9, raw=None)]

    def embed(self, img, face):
        x, y, s = (int(v) for v in face.box[:3])
        patch = img[y:y + s, x:x + s].reshape(-1, 3).mean(axis=0)
        return emb_for(patch)


def gallery(tmp_path, *names, **kw):
    g = Gallery(tmp_path / "faces", **kw)
    for n in names:
        g.enroll(n, [emb_for(COLOURS[n]) for _ in range(3)])
    return g


def frame_with(people, size=(720, 1280)):
    """people: [(name, x, y, w, h)] normalised boxes; paints each head region in the person's colour."""
    img = np.zeros((*size, 3), np.uint8)
    H, W = size
    dets = []
    for name, x, y, w, h in people:
        x0, y0, x1, y1 = int(x * W), int(y * H), int((x + w) * W), int((y + h * 0.4) * H)
        img[y0:y1, x0:x1] = COLOURS[name]
        dets.append(Detection(x=x, y=y, w=w, h=h, score=0.9))
    return img, dets


# ------------------------------------------------------------------ gallery
def test_enrol_match_and_reject_strangers(tmp_path):
    g = gallery(tmp_path, "andy", "sam")
    assert g.match(emb_for(COLOURS["andy"])).name == "andy"
    assert g.match(emb_for(COLOURS["sam"])).name == "sam"
    assert g.match(emb_for(COLOURS["jo"])).name is None              # not enrolled -> unknown, not a guess


def test_lookalikes_give_no_answer_instead_of_a_guess(tmp_path):
    g = gallery(tmp_path, "andy", "twin")
    m = g.match(emb_for(COLOURS["andy"]))
    assert m.name is None and m.score - m.runner_up < g.margin


def test_gallery_persists_and_delete_forgets(tmp_path):
    gallery(tmp_path, "andy")
    g2 = Gallery(tmp_path / "faces")
    assert g2.people() == {"andy": 3}
    assert g2.delete("andy") and len(Gallery(tmp_path / "faces")) == 0
    assert not (tmp_path / "faces" / "andy.npy").exists()


def test_only_numbers_are_stored_never_images(tmp_path):
    gallery(tmp_path, "andy", "sam")
    files = sorted(p.name for p in (tmp_path / "faces").iterdir())
    assert files == ["andy.npy", "index.json", "sam.npy"]


@pytest.mark.parametrize("bad", ["", "../etc", "Andy Smith", "1andy", "a" * 40])
def test_names_are_validated(bad):
    with pytest.raises(ValueError):
        normalise_name(bad)


def test_names_are_case_insensitive(tmp_path):
    g = Gallery(tmp_path / "faces")
    g.enroll("Andy", [emb_for(COLOURS["andy"])])
    assert g.people() == {"andy": 1}


# ------------------------------------------------------------------ matcher
def test_matcher_names_people_from_their_head_region(tmp_path):
    m = FaceMatcher(StandInEngine(), gallery(tmp_path, "andy", "sam"))
    img, dets = frame_with([("andy", 0.1, 0.2, 0.15, 0.7), ("sam", 0.6, 0.2, 0.15, 0.7)])
    out = m.annotate(img, dets)
    assert [d.name for d in out] == ["andy", "sam"]


def test_matcher_skips_people_too_small_to_recognise(tmp_path):
    eng = StandInEngine()
    m = FaceMatcher(eng, gallery(tmp_path, "andy"))
    img, dets = frame_with([("andy", 0.5, 0.45, 0.01, 0.03)])         # a few pixels: far away
    assert m.annotate(img, dets)[0].name is None and eng.detect_calls == 0


def test_matcher_is_a_no_op_with_an_empty_gallery(tmp_path):
    eng = StandInEngine()
    img, dets = frame_with([("andy", 0.1, 0.2, 0.15, 0.7)])
    FaceMatcher(eng, Gallery(tmp_path / "empty")).annotate(img, dets)
    assert eng.detect_calls == 0 and dets[0].name is None


def test_back_of_head_gives_no_name(tmp_path):
    m = FaceMatcher(StandInEngine(), gallery(tmp_path, "andy"))
    img = np.zeros((720, 1280, 3), np.uint8)                          # no face pixels at all
    d = Detection(x=0.1, y=0.2, w=0.15, h=0.7, score=0.9)
    assert m.annotate(img, [d])[0].name is None


def test_track_keeps_the_name_after_they_turn_away(tmp_path):
    m = FaceMatcher(StandInEngine(), gallery(tmp_path, "andy"))
    tr = Tracker()
    for i in range(3):                                                # facing the drone
        img, dets = frame_with([("andy", 0.3 + 0.005 * i, 0.2, 0.15, 0.7)])
        (t,) = tr.update(m.annotate(img, dets), i * 0.1)
    assert t.name == "andy"
    for i in range(3, 6):                                             # turned away: no face
        d = Detection(x=0.3 + 0.005 * i, y=0.2, w=0.15, h=0.7, score=0.9)
        (t,) = tr.update(m.annotate(np.zeros((720, 1280, 3), np.uint8), [d]), i * 0.1)
    assert t.name == "andy"


# ------------------------------------------------------------------ goto_person end to end (stand-in faces)
def test_goto_person_picks_the_face_matched_person(tmp_path):
    from ground.arbiter import Command
    from ground.follow import BehaviorRunner
    from ground.station import Station
    from tests.test_follow import FakeLink, wait_for

    m = FaceMatcher(StandInEngine(), gallery(tmp_path, "andy", "sam"))

    def perceive():
        img, dets = frame_with([("sam", 0.2, 0.15, 0.12, 0.85), ("andy", 0.6, 0.25, 0.08, 0.72)])
        return Perception(t=time.monotonic(), detections=m.annotate(img, dets), frame=img)

    link = FakeLink()
    st = Station(link, log_path=tmp_path / "d.jsonl")
    st.behaviors = BehaviorRunner(st, perceive, hz=50)
    st.submit(Command(source="voice", action="goto_person", target="andy"))
    assert wait_for(lambda: st.behaviors.status.state == "following")
    locked = [t for t in st.behaviors.status.tracks if t.id == st.behaviors.status.track_id][0]
    assert locked.name == "andy" and locked.det.x == pytest.approx(0.6)
    st.behaviors.stop("test")


# ------------------------------------------------------------------ CLI
@pytest.fixture
def cli(tmp_path, monkeypatch):
    import cv2

    import ground.faces.engine as engine_mod
    from ground.faces.__main__ import main

    monkeypatch.setattr(engine_mod, "FaceEngine", StandInEngine)

    def photo(name, colour):
        img = np.zeros((400, 400, 3), np.uint8)
        img[100:300, 100:300] = colour
        p = tmp_path / name
        cv2.imwrite(str(p), img)
        return p

    def run(*args):
        return main(["--dir", str(tmp_path / "faces"), *args])
    return run, photo, tmp_path


def test_cli_enrol_needs_consent(cli, capsys):
    run, photo, tmp = cli
    assert run("enroll", "andy", str(photo("a.png", COLOURS["andy"]))) == 2
    assert "consent" in capsys.readouterr().out
    assert not (tmp / "faces" / "andy.npy").exists()


def test_cli_enrol_list_check_delete(cli, capsys):
    run, photo, tmp = cli
    photos = [str(photo(f"a{i}.png", COLOURS["andy"])) for i in range(3)]
    assert run("enroll", "andy", *photos, "--consent") == 0
    assert run("list") == 0 and "andy: 3" in capsys.readouterr().out
    assert run("check", str(photo("t.png", COLOURS["andy"]))) == 0
    assert "andy" in capsys.readouterr().out
    assert run("delete", "andy") == 0 and not (tmp / "faces" / "andy.npy").exists()


def test_cli_warns_about_a_photo_of_someone_else(cli, capsys):
    run, photo, _ = cli
    andy = [str(photo(f"a{i}.png", COLOURS["andy"])) for i in range(3)]
    assert run("enroll", "andy", *andy, str(photo("x.png", COLOURS["sam"])), "--consent") == 0
    out = capsys.readouterr().out
    assert "x.png looks unlike the others" in out and "a0.png looks unlike" not in out


def test_cli_warning_names_the_right_photo_when_one_was_skipped(cli, capsys):
    run, photo, _ = cli
    files = [photo("blank.png", (0, 0, 0))] + [photo(f"a{i}.png", COLOURS["andy"]) for i in range(3)]
    files.append(photo("x.png", COLOURS["sam"]))
    assert run("enroll", "andy", *map(str, files), "--consent") == 0
    out = capsys.readouterr().out
    assert "x.png looks unlike the others" in out
    assert "a2.png looks unlike" not in out          # before the fix the warning shifted onto a2.png


def test_cli_rejects_photos_with_no_face(cli, capsys):
    run, photo, tmp = cli
    assert run("enroll", "andy", str(photo("blank.png", (0, 0, 0))), "--consent") == 1
    assert "no face" in capsys.readouterr().out
