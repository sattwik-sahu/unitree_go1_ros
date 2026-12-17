"""Film a recording: replay the logged motion and encode the frames with ffmpeg."""

from __future__ import annotations

from pathlib import Path
import shutil
import subprocess

import numpy as np
import omni.replicator.core as rep
from pxr import Gf, UsdGeom
import isaacsim.core.experimental.utils.stage as stage_utils

from go1_sim.recording import Recording
from go1_sim.scene import Go1

CAMERA = '/World/camera'


def load_captions(path: Path | None, start: float) -> list[tuple[float, str]]:
    """Lines of ``<unix time> <text>``, made relative to the first recorded sample."""
    if path is None or not path.exists():
        return []
    captions = []
    for line in path.read_text().splitlines():
        stamp, _, text = line.partition(' ')
        if text.strip():
            captions.append((float(stamp) - start, text.strip()))
    return sorted(captions)


def _drawtext(captions: list[tuple[float, str]], end: float, size: int) -> str:
    filters = []
    for (t0, text), t1 in zip(captions, [c[0] for c in captions[1:]] + [end]):
        text = text.replace('\\', '\\\\').replace("'", '’').replace(':', '\\:').replace('%', '\\%')
        filters.append(f"drawtext=text='{text}':x=(w-text_w)/2:y=h-th-{size}:fontsize={size}:fontcolor=white"
                       f":box=1:boxcolor=black@0.55:boxborderw={size // 2}:enable='between(t,{t0:.2f},{t1:.2f})'")
    return ','.join(filters)


class Camera:
    """A chase camera: behind and beside the robot, following it smoothly."""

    def __init__(self, offset=(-1.2, -1.5, 0.65), smoothing: float = 0.05):
        self.offset, self.smoothing = np.array(offset), smoothing
        self.target: np.ndarray | None = None
        camera = UsdGeom.Camera.Define(stage_utils.get_current_stage(backend='usd'), CAMERA)
        camera.CreateFocalLengthAttr(18.0)
        self._op = UsdGeom.Xformable(camera).AddTransformOp()

    def follow(self, position: np.ndarray) -> None:
        """Move the camera after the robot at ``position``."""
        aim = position * np.array([1.0, 1.0, 0.0]) + np.array([0.0, 0.0, 0.25])
        self.target = aim if self.target is None else self.target + self.smoothing * (aim - self.target)
        eye = self.target + self.offset
        view = Gf.Matrix4d().SetLookAt(Gf.Vec3d(*eye), Gf.Vec3d(*self.target), Gf.Vec3d(0, 0, 1))
        self._op.Set(view.GetInverse())


def render(app, go1: Go1, recording: Recording, out: Path, size: tuple[int, int], captions: Path | None) -> None:
    """Replay ``recording`` in front of a chase camera and encode it to ``out``."""
    if not shutil.which('ffmpeg'):
        raise SystemExit('ffmpeg is needed to encode the video.')
    camera = Camera()
    product = rep.create.render_product(CAMERA, size)
    rgb = rep.annotators.get('rgb')
    rgb.attach(product)

    duration = len(recording) / recording.rate
    text = _drawtext(load_captions(captions, recording.time[0]), duration, max(14, size[1] // 24))
    out.parent.mkdir(parents=True, exist_ok=True)
    encode = ['ffmpeg', '-loglevel', 'error', '-y', '-f', 'rawvideo', '-pix_fmt', 'rgb24',
              '-s', f'{size[0]}x{size[1]}', '-r', f'{recording.rate}', '-i', '-']
    if text:
        encode += ['-vf', text]
    encode += ['-c:v', 'libx264', '-pix_fmt', 'yuv420p', '-crf', '23', str(out)]
    ffmpeg = subprocess.Popen(encode, stdin=subprocess.PIPE)

    # The annotator delivers a frame one app update late, so pose i is written
    # after update i + 1. The pose is set directly; physics is not stepped.
    for _ in range(4):  # warm up the renderer
        app.update()
    for i in range(len(recording) + 1):
        if i < len(recording):
            position = recording.position[i]
            go1.place(position, recording.orientation[i], recording.joints[i])
            camera.follow(position)
        app.update()
        if i == 0:
            continue
        frame = np.asarray(rgb.get_data())[..., :3]
        ffmpeg.stdin.write(np.ascontiguousarray(frame, dtype=np.uint8).tobytes())
    ffmpeg.stdin.close()
    if ffmpeg.wait() != 0:
        raise SystemExit('ffmpeg failed')
    rgb.detach()
    product.destroy()
