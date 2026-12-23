"""What the camera setup does to the robot. No user interface here (see app.py)."""

import json
import os
import re
import select
import shlex
import socket
import subprocess
import time
from pathlib import Path

import paramiko

# The computers inside the robot that the cameras are plugged into
INTERNAL = os.environ.get(
    'GO1_INTERNAL_COMPUTERS', '192.168.123.13,192.168.123.14,192.168.123.15').split(',')
USER = os.environ.get('GO1_INTERNAL_USER', 'unitree')
CAMERAS = ('face', 'chin', 'left', 'right', 'belly')
AGENT_PORT = 9210
VIDEO_PORT = 9301  # not the driver's 9201-9205, so a running driver does not get in the way
EYE = 464 / 400  # width / height of one eye
RECEIVE = ['buffer-size=4194304',
           'caps=application/x-rtp,media=video,clock-rate=90000,encoding-name=H264,payload=96',
           '!', 'rtph264depay', '!', 'h264parse', '!', 'avdec_h264', '!', 'videoconvert']
FILES = Path(__file__).resolve().parent.parent / 'internal'
FOLDER = '/usr/local/lib/go1-cameras'
UNIT = '/etc/systemd/system/go1-cameras.service'
CONFIG = '/etc/go1-cameras.json'
NEEDED = 'v4l2src jpegdec videorate videoconvert rtph264pay udpsink'


class SetupError(Exception):
    """A problem to show to the user as it is."""


def ask_agent(host, message, timeout=1.0):
    """Send one line to the agent on ``host``; return the reply or None."""
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.settimeout(timeout)
        try:
            sock.sendto(message.encode(), (host, AGENT_PORT))
            return sock.recvfrom(512)[0].decode()
        except OSError:
            return None


def cameras_on(host):
    """Return {camera: device} from the agent on ``host``; None if no agent answers."""
    reply = ask_agent(host, 'LIST')
    if reply is None or not reply.startswith('CAMERAS'):
        return None
    return dict(word.split('=', 1) for word in reply.split()[1:])


def usual_computer(name):
    """Return the internal computer a camera is normally plugged into."""
    return dict(zip(CAMERAS, (INTERNAL[min(i, len(INTERNAL) - 1)] for i in (0, 0, 1, 1, 2)))).get(name)


def reachable(host):
    """Whether something answers on the SSH port of ``host``."""
    try:
        socket.create_connection((host, 22), timeout=2.0).close()
        return True
    except OSError:
        return False


class InternalComputer:
    """An SSH connection to one of the computers inside the robot."""

    def __init__(self, host, password):
        self.host = host
        self.password = password
        self.ssh = paramiko.SSHClient()
        # The robot is on the other end of the cable and its keys are not known beforehand
        self.ssh.set_missing_host_key_policy(paramiko.AutoAddPolicy())
        try:
            self.ssh.connect(host, username=USER, password=password, timeout=8,
                             allow_agent=False, look_for_keys=False)
        except paramiko.AuthenticationException:
            raise SetupError('Wrong password') from None
        except (OSError, paramiko.SSHException) as error:
            raise SetupError(f'{host}: cannot connect ({error})') from None

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.ssh.close()

    def run(self, script, root=False, check=True):
        """Run a shell script; return its output."""
        command = 'sh -c ' + shlex.quote(script)
        if root:
            command = "sudo -S -p '' " + command
        stdin, stdout, _ = self.ssh.exec_command(command + ' 2>&1', timeout=60)
        if root:
            stdin.write(self.password + '\n')
            stdin.flush()
        stdin.channel.shutdown_write()
        output = stdout.read().decode(errors='replace').strip()
        if check and stdout.channel.recv_exit_status() != 0:
            raise SetupError(f'{self.host}: {output or "command failed: " + script}')
        return output

    def install(self):
        """Install and start the agent. Safe to repeat."""
        missing = self.run(
            'command -v python3 >/dev/null || echo python3; '
            'command -v gst-inspect-1.0 >/dev/null || { echo gstreamer; exit 0; }; '
            f'for e in {NEEDED}; do gst-inspect-1.0 $e >/dev/null 2>&1 || echo $e; done; '
            'for e in omxh264enc nvv4l2h264enc x264enc; do '
            'gst-inspect-1.0 $e >/dev/null 2>&1 && exit 0; done; echo "an H.264 encoder"'
        )
        if missing:
            raise SetupError(f'{self.host}: missing on the robot: {", ".join(missing.split(chr(10)))}')
        staging = self.run('mktemp -d')
        with self.ssh.open_sftp() as sftp:
            for file in FILES.glob('go1*'):
                sftp.put(str(file), f'{staging}/{file.name}')
        self.run(
            f'set -e; install -D -m 755 {staging}/go1_camera_agent.py {FOLDER}/go1_camera_agent.py; '
            f'install -m 644 {staging}/go1-cameras.service {UNIT}; rm -r {staging}; '
            'systemctl daemon-reload; systemctl enable go1-cameras; '
            'systemctl restart go1-cameras', root=True)
        return self.wait_for_agent()

    def wait_for_agent(self):
        for _ in range(15):
            cameras = cameras_on(self.host)
            if cameras is not None:
                return cameras
            time.sleep(0.5)
        raise SetupError(f'{self.host}: the agent does not answer: '
                         + self.run('journalctl -n 3 -o cat -u go1-cameras', root=True, check=False))

    def swap(self):
        """Exchange the devices of the two cameras on this computer."""
        cameras = cameras_on(self.host) or {}
        if len(cameras) != 2:
            raise SetupError(f'{self.host}: has {len(cameras)} camera(s), nothing to swap')
        (a, device_a), (b, device_b) = cameras.items()
        config = shlex.quote(json.dumps({a: device_b, b: device_a}))
        self.run(f'echo {config} > {CONFIG} && systemctl restart go1-cameras', root=True)
        return self.wait_for_agent()

    def uninstall(self):
        """Remove everything that install() and swap() added."""
        self.run('systemctl disable --now go1-cameras 2>/dev/null; '
                 f'rm -rf {FOLDER} {UNIT} {CONFIG}; systemctl daemon-reload', root=True)


def explain(reply):
    """Say in a few words why there is no picture, from the agent's last reply."""
    if reply is None:
        return 'no answer'
    _, state, text = reply.split(' ', 2)
    return {'streaming': 'sending, but nothing arrives. Firewall?',
            'starting': 'starting...'}.get(state, text)


def watch(host, name, width, height, stopped):
    """Yield live pictures of the left eye as RGB bytes, or a text while there are none.

    ``width`` must be a multiple of 4 (GStreamer pads the rows otherwise).
    """
    port = VIDEO_PORT + CAMERAS.index(name)
    receiver = subprocess.Popen([
        'gst-launch-1.0', '-q', 'udpsrc', f'port={port}', *RECEIVE,
        '!', 'videocrop', 'left=464',  # the left eye is the right half of the picture
        '!', 'videoscale', '!', f'video/x-raw,format=RGB,width={width},height={height}',
        '!', 'fdsink', 'fd=1', 'sync=false',
    ], stdout=subprocess.PIPE, stderr=subprocess.DEVNULL)
    pipe = receiver.stdout.fileno()
    size = width * height * 3
    data = b''
    asked = seen = 0.0
    reply = None
    try:
        while not stopped():
            now = time.monotonic()
            if now - asked > 1.0:
                asked = now
                reply = ask_agent(host, f'START {name} {port} 928 400 10 1500', 0.3) or reply
                if now - seen > 2.0:
                    yield explain(reply) if reply else 'starting...'
            if select.select([pipe], [], [], 0.2)[0]:
                chunk = os.read(pipe, 1 << 20)
                if not chunk:
                    yield 'video decoder stopped'
                    return
                data += chunk
                if len(data) >= size:
                    whole = len(data) // size * size
                    yield data[whole - size:whole]  # the newest one
                    data = data[whole:]
                    seen = time.monotonic()
    finally:
        ask_agent(host, f'STOP {name} {port}', 3.0)
        receiver.kill()
        receiver.wait()


def saved_cameras(repo):
    """Return the cameras in GO1_CAMERAS of the .env file."""
    try:
        found = re.findall(r'^GO1_CAMERAS=(.*)$', (repo / '.env').read_text(), re.M)
    except FileNotFoundError:
        return []
    names = found[-1].split('#')[0].strip().strip('"\'').split(',') if found else []
    return list(CAMERAS) if names == ['all'] else [n.strip() for n in names if n.strip()]


def save_cameras(repo, names):
    """Set GO1_CAMERAS in the .env file; keep everything else."""
    path = repo / '.env'
    template = repo / '.env.example'
    source = path if path.exists() else template
    text = source.read_text() if source.exists() else ''
    line = 'GO1_CAMERAS=' + ','.join(names)
    text, count = re.subn(r'^GO1_CAMERAS=.*$', line, text, flags=re.M)
    if not count:
        text = text.rstrip('\n') + ('\n' if text else '') + line + '\n'
    path.write_text(text)
    owner = repo.stat()
    os.chown(path, owner.st_uid, owner.st_gid)  # this container runs as root
