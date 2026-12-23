"""Camera setup for the Go1: docker compose run --rm camera_setup"""

import asyncio
import os
import threading
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import robot
from rich.segment import Segment
from rich.style import Style
from robot import CAMERAS, INTERNAL, InternalComputer, SetupError
from textual import work
from textual.app import App, ComposeResult
from textual.containers import Horizontal, Vertical
from textual.strip import Strip
from textual.widget import Widget
from textual.widgets import Button, DataTable, Footer, Input, Static
from textual.worker import get_current_worker

REPO = Path(os.environ.get('GO1_REPO', '/repo'))
HELP = 'Enter: camera on/off. Wrong picture? s swaps the pair'
OFFLINE = 'Robot not found. Is it on, and connected by cable?'


class Picture(Widget):
    """Shows a picture in the terminal: each character is two pixels, one above the other."""

    text = ''
    pixels = b''
    columns = rows = 0

    def fit(self):
        """Return the size in pixels of the largest picture that fits."""
        width = min(self.size.width, int(self.size.height * 2 * robot.EYE), 160) // 4 * 4
        return width, int(width / robot.EYE) // 2 * 2

    def show(self, picture, width=0, height=0):
        """Show RGB bytes, or a text."""
        self.text, self.pixels = (picture, b'') if isinstance(picture, str) else ('', picture)
        self.columns, self.rows = width, height // 2
        self.refresh()

    def render_line(self, y):
        if not self.pixels:
            return Strip([Segment(self.text if y == 0 else '')])
        if y >= self.rows:
            return Strip([])
        row = self.columns * 3
        top = self.pixels[2 * y * row:(2 * y + 1) * row]
        bottom = self.pixels[(2 * y + 1) * row:(2 * y + 2) * row]
        return Strip([
            Segment('▀', Style.parse('#%s on #%s' % (top[i:i + 3].hex(), bottom[i:i + 3].hex())))
            for i in range(0, row, 3)])


class CameraSetup(App):
    """One table: a row per camera, Enter turns it on or off. Next to it: the selected camera."""

    ENABLE_COMMAND_PALETTE = False
    BINDINGS = [
        ('s', 'swap', 'Swap pair'), ('u', 'uninstall', 'Uninstall'), ('q', 'quit', 'Quit')]
    CSS = """
    Screen { padding: 1 2; }
    #main { height: 1fr; }
    #left { width: 34; margin-right: 2; }
    Input { width: 34; margin-bottom: 1; }
    Button { margin-bottom: 1; }
    DataTable { height: 6; }
    #message { height: auto; margin-top: 1; }
    """

    def __init__(self):
        super().__init__()
        self.chosen = {n for n in robot.saved_cameras(REPO) if n in CAMERAS}
        self.busy = False
        self.live = {}  # {camera: internal computer}, for the live view
        self.robot_lock = threading.Lock()  # an action and the live view never overlap

    def compose(self) -> ComposeResult:
        with Horizontal(id='main'):
            with Vertical(id='left'):
                yield Input(placeholder='password (123)', password=True, compact=True)
                yield Button('Install', variant='primary', compact=True)
                yield DataTable(cursor_type='row')
            yield Picture()
        yield Static(id='message', markup=False)
        yield Footer()

    def on_mount(self):
        self.loop = asyncio.get_running_loop()
        table = self.query_one(DataTable)
        for column, width in (('On', 2), ('Camera', 6), ('Status', 14)):
            table.add_column(column, key=column, width=width)
        for name in CAMERAS:
            table.add_row(self.mark(name), name, '', key=name)
        table.focus()
        self.look()

    def mark(self, name):
        return '●' if name in self.chosen else '○'

    def on_data_table_row_selected(self, event: DataTable.RowSelected):
        name = event.row_key.value
        self.chosen ^= {name}
        event.data_table.update_cell(name, 'On', self.mark(name))
        try:
            robot.save_cameras(REPO, [n for n in CAMERAS if n in self.chosen])
            self.query_one('#message', Static).update('Saved')
        except OSError as error:
            self.query_one('#message', Static).update(f'Cannot write .env: {error}')

    # ---- live view ----

    def on_data_table_row_highlighted(self, _):
        self.preview()

    def on_resize(self, _):
        self.call_after_refresh(self.preview)

    def preview(self):
        """Show the selected camera live."""
        if self.busy:
            return
        name = CAMERAS[self.query_one(DataTable).cursor_row]
        self.workers.cancel_group(self, 'preview')
        self.query_one(Picture).show('')
        if name in self.live:
            self._preview(name, self.live[name])

    @work(thread=True, group='preview')
    def _preview(self, name, host):
        worker = get_current_worker()
        with self.robot_lock:
            widget = self.query_one(Picture)
            width, height = widget.fit()
            if worker.is_cancelled or width < 8:
                return
            for picture in robot.watch(host, name, width, height, lambda: worker.is_cancelled):
                if not worker.is_cancelled:
                    # Do not wait for the screen: it may just be closing
                    self.loop.call_soon_threadsafe(widget.show, picture, width, height)

    # ---- helpers for the worker threads ----

    def say(self, *texts):
        self.call_from_thread(
            self.query_one('#message', Static).update, '\n'.join(dict.fromkeys(texts)))

    def status(self, name, text):
        self.call_from_thread(self.query_one(DataTable).update_cell, name, 'Status', text)

    def on_all(self, job, items):
        """Run ``job`` on all items at the same time; return ({item: result}, [problems])."""
        problems = []

        def guarded(item):
            try:
                return job(item)
            except SetupError as error:
                problems.append(str(error))
            except Exception as error:  # keep the screen alive, whatever the robot does
                problems.append(f'{item}: {type(error).__name__}: {error}')
            return None
        with ThreadPoolExecutor(max(len(items), 1)) as pool:
            return dict(zip(items, pool.map(guarded, items))), problems

    def find(self):
        """Refresh the table; return {camera: internal computer}."""
        found, _ = self.on_all(robot.cameras_on, INTERNAL)
        online, _ = self.on_all(robot.reachable, INTERNAL)
        where = {name: host for host, names in found.items() for name in names or {}}
        for name in CAMERAS:
            if name in where:
                self.status(name, 'ready')
            else:
                up = online.get(robot.usual_computer(name))
                self.status(name, 'not installed' if up else 'offline')
        self.live = where
        return where, any(online.values())

    def password(self):
        return self.query_one(Input).value or '123'

    # ---- actions ----

    def on_button_pressed(self, _):
        self.install()

    def action_swap(self):
        table = self.query_one(DataTable)
        self.swap(CAMERAS[table.cursor_row])

    def action_uninstall(self):
        self.uninstall()

    def alone(job):
        """Run ``job`` in a thread, one at a time."""
        def run(self, *args):
            if self.busy:
                return
            self.busy = True
            self.workers.cancel_group(self, 'preview')
            self.query_one(Picture).show('')
            self.query_one('#message', Static).update('Working...')
            self._work(job, args)
        return run

    @work(thread=True)
    def _work(self, job, args):
        try:
            with self.robot_lock:
                job(self, *args)
        finally:
            self.busy = False
        self.call_from_thread(self.preview)

    @alone
    def look(self):
        where, online = self.find()
        if not online:
            self.say(OFFLINE)
        else:
            self.say(HELP if where else 'Press Install')

    @alone
    def install(self):
        def job(host):
            if robot.reachable(host):
                with InternalComputer(host, self.password()) as computer:
                    return computer.install()
            return None
        _, problems = self.on_all(job, INTERNAL)
        where, _ = self.find()
        self.say(*problems or [HELP if where else OFFLINE])

    @alone
    def swap(self, camera):
        where, _ = self.find()
        if camera not in where:
            self.say('Press Install')
            return

        def job(host):
            with InternalComputer(host, self.password()) as computer:
                return computer.swap()
        done, problems = self.on_all(job, [where[camera]])
        self.say(*problems or [f'Swapped {" and ".join(done[where[camera]])}'])

    @alone
    def uninstall(self):
        def job(host):
            if robot.reachable(host):
                with InternalComputer(host, self.password()) as computer:
                    computer.uninstall()
        _, problems = self.on_all(job, INTERNAL)
        self.find()
        self.say(*problems or ['Uninstalled. Restart the robot.'])


if __name__ == '__main__':
    CameraSetup().run()
