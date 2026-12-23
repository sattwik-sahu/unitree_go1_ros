"""End to end without a robot: agent with test pictures -> UDP -> node -> ROS topics."""

import importlib.util
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

import numpy as np
import pytest
import rclpy
from sensor_msgs.msg import CompressedImage, Image

AGENT = Path(__file__).parent.parent / 'internal' / 'go1_camera_agent.py'
spec = importlib.util.spec_from_file_location('agent', AGENT)
agent = importlib.util.module_from_spec(spec)
spec.loader.exec_module(agent)


def wait_until(condition, timeout=20.0, step=lambda: time.sleep(0.05)):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if condition():
            return True
        step()
    return False


def test_cameras_come_from_unitrees_table(tmp_path):
    table = tmp_path / 'patch'
    table.write_text('0 2\n1 1\n')
    cameras = agent.find_cameras(str(tmp_path / 'none'), str(table))
    assert cameras == {'chin': '/dev/video0', 'face': '/dev/video1'}


def test_saved_config_wins(tmp_path):
    config = tmp_path / 'config.json'
    config.write_text('{"face": "/dev/video7"}')
    assert agent.find_cameras(str(config)) == {'face': '/dev/video7'}


@pytest.mark.parametrize('stubborn', [False, True])
def test_free_stops_only_the_holder(tmp_path, stubborn):
    device, other = tmp_path / 'video0', tmp_path / 'video1'
    code = ('import signal,sys,time; f=open(sys.argv[1],"w"); '
            + ('signal.signal(signal.SIGTERM, signal.SIG_IGN); ' if stubborn else '')
            + 'time.sleep(60)')
    processes = [subprocess.Popen([sys.executable, '-c', code, str(p)]) for p in (device, other)]
    try:
        assert wait_until(lambda: device.exists() and agent.holders(str(device))
                          and other.exists() and agent.holders(str(other)))
        time.sleep(0.2)
        agent.free(str(device))
        assert wait_until(lambda: processes[0].poll() is not None, 2)
        assert processes[1].poll() is None
    finally:
        for process in processes:
            process.kill()


@pytest.mark.parametrize('line', [
    'START face 9201 1856 800 15', 'START face x 1856 800 15 6000', 'nonsense',
    'START face 80 1856 800 15 6000', 'START face 9201 1 1 15 6000', 'START chin 9202 1856 800 15 6000',
])
def test_bad_requests_are_refused(line):
    streams = {'face': agent.Stream('face', 'test')}
    assert ' error ' in agent.answer(line, '127.0.0.1', streams)
    assert streams['face'].process is None


def test_pictures_reach_ros_and_stop():
    server = subprocess.Popen([sys.executable, str(AGENT), '--fake', 'face,left', '--port', '9310'])
    node = subprocess.Popen(
        ['ros2', 'run', 'go1_cameras', 'camera_node', '--ros-args', '-r', '__ns:=/go1',
         '-p', 'cameras:=[face]', '-p', 'eyes:=[left,right]', '-p', 'face.host:=127.0.0.1',
         '-p', 'agent_port:=9310'], start_new_session=True)
    rclpy.init()
    listener = rclpy.create_node('listener')
    got = {}

    def listen(eye):
        base = f'/go1/camera/face/{eye}/image_raw'
        listener.create_subscription(Image, base, lambda m: got.update({eye: m}), 1)
        listener.create_subscription(
            CompressedImage, base + '/compressed', lambda m: got.update({eye + '_jpeg': m}), 1)

    try:
        listen('left')
        listen('right')
        assert wait_until(lambda: len(got) == 4,
                          step=lambda: rclpy.spin_once(listener, timeout_sec=0.1)), got.keys()
        for eye in ('left', 'right'):
            message = got[eye]
            assert (message.width, message.height, message.step) == (928, 800, 928 * 3)
            assert message.encoding == 'bgr8'
            assert message.header.frame_id == 'camera_optical_face'
            assert len(message.data) == 928 * 800 * 3
            assert bytes(got[eye + '_jpeg'].data[:2]) == b'\xff\xd8'

        # SMPTE bars run white ... blue: the picture's first half is the RIGHT eye
        def corner(message):
            return np.frombuffer(message.data, np.uint8).reshape(800, 928, 3)[100, 20].astype(int)
        assert corner(got['right']).min() > 150  # white bar
        assert np.ptp(corner(got['left'])) > 80  # a coloured bar

        # Ctrl-C: the robot must stop streaming at once
        os.killpg(node.pid, signal.SIGINT)
        assert node.wait(10) == 0
        assert wait_until(lambda: subprocess.run(
            ['pgrep', '-P', str(server.pid)], stdout=subprocess.DEVNULL).returncode == 1, 3)
    finally:
        listener.destroy_node()
        rclpy.shutdown()
        for process in (node, server):
            if process.poll() is None:
                process.kill()
