"""Show the drone camera.   python -m ground.video.view [--codec h265] [--port 5600]"""

from __future__ import annotations

import argparse
import time

from ground.video.source import VideoSource


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--codec", default="h264", choices=["h264", "h265"],
                    help="h264 = Gazebo, h265 = real drone")
    ap.add_argument("--port", type=int, default=5600)
    args = ap.parse_args()

    import cv2

    with VideoSource(args.codec, args.port) as src:
        t0, n = time.monotonic(), 0
        for frame in src.frames():
            n += 1
            fps = n / max(time.monotonic() - t0, 1e-6)
            cv2.putText(frame, f"{frame.shape[1]}x{frame.shape[0]}  {fps:4.1f} fps", (10, 28),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)
            cv2.imshow("wavelock camera (q to quit)", frame)
            if cv2.waitKey(1) & 0xFF == ord("q"):
                break
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
