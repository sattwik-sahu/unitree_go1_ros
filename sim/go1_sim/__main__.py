"""Simulated Go1 for the ``unitree_go1_ros`` driver.

Run with Isaac Sim's Python::

    ./python.sh -m go1_sim run --urdf go1.urdf --package-path src/go1_description
    ./python.sh -m go1_sim render run.npz --out run.mp4 --urdf ... --package-path ...

The sim image sets ``GO1_SIM_URDF`` and ``GO1_SIM_DESCRIPTION``, so there
``run`` and ``render run.npz --out run.mp4`` are enough.

``run`` plays the robot on UDP ports 8007 (low level) and 8082 (high level), in
real time. Point the driver's ``robot_ip`` at this machine and nothing else
changes. ``render`` films a recording made with ``run --record``.
"""

from __future__ import annotations

import argparse
import logging
import os
from pathlib import Path
import signal
import time

log = logging.getLogger('go1_sim')

READY = Path('/tmp/go1_sim.ready')
"""Exists while the simulator is up and listening."""


def _interrupt(*_) -> None:
    raise KeyboardInterrupt


def _env_path(name: str) -> Path | None:
    value = os.environ.get(name)
    return Path(value) if value else None


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    """Parse the command line."""
    common = argparse.ArgumentParser(add_help=False)
    common.add_argument('--urdf', type=Path, default=_env_path('GO1_SIM_URDF'),
                        required=_env_path('GO1_SIM_URDF') is None,
                        help='Go1 URDF, the xacro output (env GO1_SIM_URDF)')
    common.add_argument('--package-path', type=Path, default=_env_path('GO1_SIM_DESCRIPTION'),
                        required=_env_path('GO1_SIM_DESCRIPTION') is None,
                        help='go1_description folder, for package:// mesh paths (env GO1_SIM_DESCRIPTION)')
    common.add_argument('--cache', type=Path, default=Path.home() / '.cache' / 'go1_sim',
                        help='where the converted USD is kept (default: %(default)s)')
    common.add_argument('--engine', choices=['newton', 'physx'], default='newton',
                        help='physics engine; Isaac Lab trains with Newton (default: %(default)s)')
    common.add_argument('--device', default='cuda:0',
                        help='physics device (default: %(default)s). Newton on cpu is too slow for real time')
    common.add_argument('--physics-hz', type=float, default=500.0,
                        help='physics and motor update rate (default: %(default)s)')

    parser = argparse.ArgumentParser(prog='go1_sim', description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    commands = parser.add_subparsers(dest='command', required=True)
    run = commands.add_parser('run', parents=[common], help='play the robot in real time')
    run.add_argument('--duration', type=float, help='stop after this many seconds (default: run until stopped)')
    run.add_argument('--record', type=Path, help='save the motion to this .npz, for `render`')
    run.add_argument('--armature', type=float, default=0.01, help='rotor inertia per joint, kg m^2')
    run.add_argument('--friction', type=float, default=0.1, help='joint friction, Nm')

    render = commands.add_parser('render', parents=[common], help='film a recording')
    render.add_argument('recording', type=Path)
    render.add_argument('--out', type=Path, required=True, help='video file, e.g. run.mp4')
    render.add_argument('--captions', type=Path, help='lines of "<unix time> <text>" to overlay')
    render.add_argument('--size', type=int, nargs=2, default=(960, 540), metavar=('W', 'H'))
    return parser.parse_args(argv)


def main(argv: list[str] | None = None) -> None:
    """Start Isaac Sim, build the scene, then run the robot or render a recording."""
    args = parse_args(argv)
    handler = logging.StreamHandler()
    handler.setFormatter(logging.Formatter('[go1_sim] %(levelname)s %(message)s'))
    log.addHandler(handler)
    log.setLevel(logging.INFO)
    log.propagate = False

    started = time.monotonic()
    from isaacsim import SimulationApp

    extra = [f'--/exts/isaacsim.core.simulation_manager/default_engine={args.engine}']
    if args.engine == 'newton':
        extra += ['--enable', 'isaacsim.physics.newton', '--enable', 'isaacsim.physics.newton.tensors']
    app = SimulationApp({'headless': True, 'extra_args': extra})

    import omni.timeline

    from go1_sim import scene

    usd = scene.import_urdf(args.urdf.resolve(), args.package_path.resolve(), args.cache)
    articulation = scene.build(usd, args.engine, 1.0 / args.physics_hz, args.device)
    app.update()
    omni.timeline.get_timeline_interface().play()
    app.update()

    if args.command == 'run':
        from go1_sim import protocol
        from go1_sim.link import Endpoint, HIGH_PORT, LOW_PORT
        from go1_sim.recording import Recording
        from go1_sim.run import Simulator

        go1 = scene.Go1(articulation, args.armature, args.friction)
        low, high = Endpoint(LOW_PORT, protocol.decode_low_cmd), Endpoint(HIGH_PORT, protocol.decode_high_cmd)
        sim = Simulator(go1, 1.0 / args.physics_hz, low, high, Recording() if args.record else None)
        sim.lie_down()
        log.info('Go1 ready after %.0f s (%s, %.0f Hz): lying down, motors passive. Waiting for a driver on '
                 'UDP %d (low) or %d (high).', time.monotonic() - started, args.engine, args.physics_hz, LOW_PORT,
                 HIGH_PORT)
        signal.signal(signal.SIGTERM, _interrupt)
        signal.signal(signal.SIGINT, _interrupt)  # Kit installs its own handler; compose stops with SIGINT
        READY.touch()  # for the container healthcheck
        try:
            sim.run(args.duration)
        except KeyboardInterrupt:
            pass
        finally:
            if sim.recording is not None:
                sim.recording.save(args.record)
                log.info('Saved %d samples to %s', len(sim.recording), args.record)
            READY.unlink(missing_ok=True)
            low.close()
            high.close()
    else:
        from go1_sim.recording import Recording
        from go1_sim.render import render

        go1 = scene.Go1(articulation, 0.0, 0.0)
        render(app, go1, Recording.load(args.recording), args.out, tuple(args.size), args.captions)
        log.info('Wrote %s', args.out)
    app.close()


if __name__ == '__main__':
    main()
