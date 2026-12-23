#!/usr/bin/env python3
"""Go1 camera agent: runs on the computers INSIDE the robot, streams cameras on request.

It does nothing until the ROS 2 node (go1_cameras) asks for a camera. Then it
  1. stops the Unitree program that holds that camera (a camera allows one reader),
  2. streams it as H.264 over UDP to whoever asked,
  3. stops again when the requests stop coming (LEASE seconds).
Cameras nobody asks for keep running Unitree's software. Stopped Unitree programs come back
at the next robot reboot.

Python 3.6 standard library only: the internal computers run
Ubuntu 18.04 and have no internet.

Protocol (UDP, one text line per datagram):
  -> START <camera> <port> <width> <height> <fps> <kbps>   repeat about once per second
  -> STOP <camera> <port>
  -> LIST
  <- <camera> <starting|streaming|busy|error> <text>
  <- CAMERAS <camera>=<device> ...
"""

import argparse
import glob
import json
import os
import re
import signal
import socket
import subprocess
import time

PORT = 9210
LEASE = 5.0  # s without a request until a stream stops
RETRY = 3.0  # s between attempts to start a failing stream
CONFIG = '/etc/go1-cameras.json'  # optional {"face": "/dev/video1", ...}, written by the setup
# Unitree's own table on each internal computer: one "<video device number> <camera number>" per line
UNITREE_TABLE = '/home/*/Unitree/autostart/camerarosnode/cameraRosNode/patch'
NAMES = {1: 'face', 2: 'chin', 3: 'left', 4: 'right', 5: 'belly'}
SIZES = ((1856, 800), (928, 400))
DEFAULTS = {  # by the last part of the internal computer's address, if Unitree's table is missing
    '13': {'face': '/dev/video1', 'chin': '/dev/video0'},
    '14': {'left': '/dev/video1', 'right': '/dev/video0'},
    '15': {'belly': '/dev/video0'},
}


def find_cameras(config=CONFIG, table=UNITREE_TABLE):
    """Return {camera name: device} for this computer."""
    try:
        with open(config) as f:
            return json.load(f)
    except FileNotFoundError:
        pass
    for path in glob.glob(table):
        with open(path) as f:
            rows = re.findall(r'^\s*(\d+)\s+([1-5])\s*$', f.read(), re.M)
        if rows:
            return {NAMES[int(camera)]: '/dev/video' + device for device, camera in rows}
    addresses = subprocess.run(['hostname', '-I'], stdout=subprocess.PIPE).stdout.decode()
    for last in re.findall(r'\b192\.168\.123\.(\d+)\b', addresses):
        if last in DEFAULTS:
            return DEFAULTS[last]
    return {}


def holders(device):
    """Return the PIDs of the processes that have ``device`` open."""
    device = os.path.realpath(device)
    found = set()
    for fd in glob.glob('/proc/[0-9]*/fd/*'):
        try:
            if os.readlink(fd) == device:
                found.add(int(fd.split('/')[2]))
        except OSError:
            pass  # the process ended while we looked
    return found - {os.getpid()}


def free(device):
    """Stop whatever holds ``device``: politely first, then by force."""
    for sig, patience in ((signal.SIGTERM, 2.0), (signal.SIGKILL, 1.0)):
        pids = holders(device)
        for pid in pids:
            try:
                with open('/proc/%d/cmdline' % pid) as f:
                    command = f.read().replace('\0', ' ').strip()
                print('%s: stopping process %d (%s)' % (device, pid, command), flush=True)
                os.kill(pid, sig)
            except OSError:
                pass
        end = time.monotonic() + patience
        while pids and time.monotonic() < end:
            time.sleep(0.1)
            pids = holders(device)
        if not pids:
            return


def has_element(name):
    return subprocess.run(['gst-inspect-1.0', name], stdout=subprocess.DEVNULL,
                          stderr=subprocess.DEVNULL).returncode == 0


def encoder(fps, kbps):
    """H.264 encoder: the Jetson's hardware (the one Unitree's SDK uses), else software."""
    if has_element('omxh264enc'):
        return ('omxh264enc control-rate=2 bitrate=%d iframeinterval=%d insert-sps-pps=true'
                % (kbps * 1000, fps))
    if has_element('nvv4l2h264enc'):
        return ('nvvidconv ! video/x-raw(memory:NVMM),format=NV12 ! nvv4l2h264enc '
                'bitrate=%d iframeinterval=%d insert-sps-pps=true' % (kbps * 1000, fps))
    return ('x264enc tune=zerolatency speed-preset=ultrafast bitrate=%d key-int-max=%d'
            % (kbps, fps))


def pipeline(device, host, port, width, height, fps, kbps):
    """Build the gst-launch command line. The device 'test' gives a test picture;
    'test:ball' and so on choose a videotestsrc pattern."""
    if device.startswith('test'):
        source = ('videotestsrc is-live=true pattern=%s ! '
                  'video/x-raw,width=%d,height=%d,framerate=30/1 ! '
                  'videorate drop-only=true max-rate=%d'
                  % (device[5:] or 'smpte', width, height, fps))
    else:
        source = ('v4l2src device=%s ! image/jpeg,width=%d,height=%d ! '
                  'videorate drop-only=true max-rate=%d ! jpegdec'
                  % (device, width, height, fps))
    return (
        'gst-launch-1.0 -q %s ! queue max-size-buffers=2 leaky=downstream ! '
        'videoconvert ! video/x-raw,format=I420 ! %s ! video/x-h264,stream-format=byte-stream ! '
        'rtph264pay config-interval=1 pt=96 mtu=1400 ! udpsink host=%s port=%d sync=false'
        % (source, encoder(fps, kbps), host, port)).split()


class Stream:
    """One camera."""

    def __init__(self, name, device):
        self.name = name
        self.device = device
        self.client = None  # (address, port) that receives the video
        self.settings = None
        self.lease = 0.0
        self.process = None
        self.started = 0.0

    def request(self, host, port, settings):
        """Serve ``host``; return (state, text)."""
        now = time.monotonic()
        client = (host, port)
        if self.client not in (None, client):
            return 'busy', 'already streaming to %s:%d' % self.client
        self.lease = now + LEASE
        if not self.device.startswith('test') and not os.path.exists(self.device):
            return 'error', '%s does not exist on the robot' % self.device
        if self.client is None or self.settings != settings:
            self.stop()
            self.client, self.settings, self.lease = client, settings, now + LEASE
            self.start()
        if self.process.poll() is None:
            alive = time.monotonic() - self.started > 2.0
            return ('streaming' if alive else 'starting'), self.device
        if now - self.started > RETRY:
            self.start()
        return 'error', 'the stream stopped; see: journalctl -u go1-cameras'

    def start(self):
        if not self.device.startswith('test'):
            free(self.device)
        command = pipeline(self.device, self.client[0], self.client[1], *self.settings)
        print('%s: %s' % (self.name, ' '.join(command)), flush=True)
        self.process = subprocess.Popen(command)
        self.started = time.monotonic()

    def stop(self):
        if self.process and self.process.poll() is None:
            self.process.terminate()
            try:
                self.process.wait(3.0)
            except subprocess.TimeoutExpired:
                self.process.kill()
                self.process.wait()
        if self.client:
            print('%s: stopped' % self.name, flush=True)
        self.process = self.client = self.settings = None


def answer(line, host, streams):
    """Handle one request line; return the reply."""
    words = line.split()
    if words == ['LIST']:
        return ' '.join(['CAMERAS'] + ['%s=%s' % (s.name, s.device) for s in streams.values()])
    if len(words) < 3 or words[0] not in ('START', 'STOP'):
        return '- error bad request'
    name = words[1]
    if name not in streams:
        return '%s error this computer has no such camera' % name
    stream = streams[name]
    try:
        numbers = [int(w) for w in words[2:]]
        if words[0] == 'STOP':
            if stream.client == (host, numbers[0]):
                stream.stop()
            return '%s stopped -' % name
        port, width, height, fps, kbps = numbers
    except ValueError:
        return '%s error bad request' % name
    if not (1024 <= port <= 65535 and (width, height) in SIZES
            and 1 <= fps <= 30 and 100 <= kbps <= 50000):
        return '%s error settings out of range' % name
    return ' '.join((name,) + stream.request(host, port, (width, height, fps, kbps)))


def serve(cameras, port):
    streams = {name: Stream(name, device) for name, device in cameras.items()}
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(('', port))
    sock.settimeout(0.5)
    print('go1-cameras: port %d, cameras: %s' % (port, cameras or 'none'), flush=True)
    try:
        while True:
            try:
                data, address = sock.recvfrom(512)
                reply = answer(data.decode('ascii', 'replace'), address[0], streams)
                sock.sendto(reply.encode(), address)
            except socket.timeout:
                pass
            except OSError as error:  # e.g. the client's network went away
                print('go1-cameras: %s' % error, flush=True)
            for stream in streams.values():
                if stream.client and time.monotonic() > stream.lease:
                    stream.stop()
    finally:
        for stream in streams.values():
            stream.stop()


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('--port', type=int, default=PORT)
    parser.add_argument('--fake', metavar='CAMERAS',
                        help='stream test pictures for these cameras, e.g. face,left')
    args = parser.parse_args()
    signal.signal(signal.SIGTERM, lambda *_: exit(0))
    cameras = {n: 'test' for n in args.fake.split(',')} if args.fake else find_cameras()
    try:
        serve(cameras, args.port)
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
