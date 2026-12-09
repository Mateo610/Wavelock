"""Face gallery tool. Enrol only people who said yes; photos are read once and never stored.

    python -m ground.faces enroll andy photos/andy*.jpg --consent     # 3-10 clear photos, different angles
    python -m ground.faces list
    python -m ground.faces check photos/test.jpg                      # who does it think this is?
    python -m ground.faces webcam                                     # live test with Pablo's webcam
    python -m ground.faces delete andy                                # forget someone completely
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

import numpy as np

from ground.faces.gallery import DEFAULT_DIR, Gallery, normalise_name

MIN_ENROL_FACE_PX = 80


def _read(path: Path):
    import cv2

    img = cv2.imread(str(path))
    if img is None:
        raise ValueError(f"can't read image {path}")
    h, w = img.shape[:2]
    if max(h, w) > 1600:                                   # phone photos: faster, same accuracy
        s = 1600 / max(h, w)
        img = cv2.resize(img, (int(w * s), int(h * s)))
    return img


def enroll_embeddings(engine, photos: list[Path], log=print) -> list[tuple[Path, np.ndarray]]:
    """(photo, embedding) for each usable photo. Keeps the pairing: skipped photos don't shift it."""
    out = []
    for p in photos:
        img = _read(p)
        faces = engine.detect(img)
        if not faces:
            log(f"  skip {p.name}: no face found")
            continue
        if len(faces) > 1:
            log(f"  skip {p.name}: {len(faces)} faces. Use photos with only this person in them")
            continue
        f = faces[0]
        if min(f.box[2], f.box[3]) < MIN_ENROL_FACE_PX:
            log(f"  skip {p.name}: face too small ({int(f.box[2])} px); use a closer photo")
            continue
        out.append((p, engine.embed(img, f)))
        log(f"  ok   {p.name}")
    return out


def consistency(embs: list[np.ndarray]) -> list[float]:
    """Each photo's similarity to the average of the others: low = probably a different person."""
    if len(embs) < 3:
        return []
    m = np.stack(embs)
    out = []
    for i in range(len(embs)):
        rest = np.delete(m, i, axis=0).mean(axis=0)
        out.append(float(m[i] @ (rest / np.linalg.norm(rest))))
    return out


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--dir", type=Path, default=DEFAULT_DIR, help=f"gallery folder (default {DEFAULT_DIR})")
    sub = ap.add_subparsers(dest="cmd", required=True)
    e = sub.add_parser("enroll", help="add a person from photos")
    e.add_argument("name")
    e.add_argument("photos", nargs="+", type=Path)
    e.add_argument("--consent", action="store_true", help="this person agreed to be recognised by the drone")
    sub.add_parser("list")
    d = sub.add_parser("delete")
    d.add_argument("name")
    c = sub.add_parser("check")
    c.add_argument("photos", nargs="+", type=Path)
    w = sub.add_parser("webcam")
    w.add_argument("--index", type=int, default=0)
    args = ap.parse_args(argv)
    gallery = Gallery(args.dir)

    if args.cmd == "list":
        people = gallery.people()
        print("\n".join(f"{n}: {k} photo(s)" for n, k in people.items()) or "(nobody enrolled)")
        print(f"stored in {gallery.root}")
        return 0
    if args.cmd == "delete":
        print(f"deleted {args.name}" if gallery.delete(args.name) else f"{args.name} wasn't enrolled")
        return 0

    from ground.faces.engine import FaceEngine

    engine = FaceEngine()
    if args.cmd == "enroll":
        if not args.consent:
            print("Refusing: add --consent to confirm this person agreed to be recognised by the drone.")
            return 2
        name = normalise_name(args.name)
        used = enroll_embeddings(engine, args.photos)
        embs = [e for _, e in used]
        for (p, _), s in zip(used, consistency(embs), strict=False):
            if s < gallery.threshold:
                print(f"  warning: {p.name} looks unlike the others (similarity {s:.2f}). Wrong person?")
        if len(embs) < 3:
            print(f"only {len(embs)} usable photo(s); 3-10 from different angles/lighting work much better")
        if not embs:
            return 1
        n = gallery.enroll(name, embs)
        print(f"enrolled {name}: {n} embedding(s) in {gallery.root} (photos not stored)")
        return 0
    if args.cmd == "check":
        for p in args.photos:
            img = _read(p)
            faces = engine.detect(img)
            if not faces:
                print(f"{p.name}: no face")
            for f in faces:
                m = gallery.match(engine.embed(img, f))
                print(f"{p.name}: {m.name or 'unknown'} (best {m.score:.2f}, runner-up {m.runner_up:.2f}, "
                      f"face {int(f.box[2])} px)")
        return 0
    if args.cmd == "webcam":
        return webcam(engine, gallery, args.index)
    return 1


def webcam(engine, gallery, index: int) -> int:
    import cv2

    cap = cv2.VideoCapture(index)
    if not cap.isOpened():
        print(f"no webcam at index {index}")
        return 1
    print("q quits")
    while True:
        ok, frame = cap.read()
        if not ok:
            break
        for f in engine.detect(frame):
            m = gallery.match(engine.embed(frame, f))
            x, y, w, h = (int(v) for v in f.box)
            colour = (60, 220, 60) if m.name else (0, 200, 255)
            cv2.rectangle(frame, (x, y), (x + w, y + h), colour, 2)
            cv2.putText(frame, f"{m.name or '?'} {m.score:.2f} ({w}px)", (x, max(18, y - 6)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, colour, 2)
        cv2.imshow("wavelock faces (q quits)", frame)
        if cv2.waitKey(1) & 0xFF == ord("q"):
            break
    cap.release()
    cv2.destroyAllWindows()
    return 0


if __name__ == "__main__":
    sys.exit(main())
