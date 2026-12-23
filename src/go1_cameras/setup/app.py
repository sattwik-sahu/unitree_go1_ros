"""Camera setup for the Go1: docker compose run --rm camera_setup"""

import os
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import robot
from robot import CAMERAS, INTERNAL, InternalComputer, SetupError
from textual import work
from textual.app import App, ComposeResult
from textual.containers import Horizontal
from textual.widgets import Button, DataTable, Footer, Input, Static

REPO = Path(os.environ.get('GO1_REPO', '/repo'))
PICTURES = 'camera_check'


class CameraSetup(App):
    """One table: a row per camera, Enter turns it on or off."""

    ENABLE_COMMAND_PALETTE = False
    BINDINGS = [
        ('s', 'swap', 'Swap pair'), ('u', 'uninstall', 'Uninstall'), ('q', 'quit', 'Quit')]
    CSS = """
    Screen { padding: 1 2; }
    Horizontal { height: 1; margin-bottom: 1; }
    Input { width: 26; margin-right: 2; }
    Button { margin-right: 2; }
    DataTable { height: 7; width: 48; }
    #message { margin-top: 1; }
    """

    def __init__(self):
        super().__init__()
        self.chosen = {n for n in robot.saved_cameras(REPO) if n in CAMERAS}
        self.busy = False

    def compose(self) -> ComposeResult:
        with Horizontal():
            yield Input(placeholder='password (123)', password=True, compact=True)
            yield Button('Install', id='install', variant='primary', compact=True)
            yield Button('Test', id='test', compact=True)
        yield DataTable(cursor_type='row')
        yield Static(id='message', markup=False)
        yield Footer()

    def on_mount(self):
        table = self.query_one(DataTable)
        for column, width in (('On', 4), ('Camera', 8), ('Status', 28)):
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
        return where, any(online.values())

    def password(self):
        return self.query_one(Input).value or '123'

    # ---- actions ----

    def on_button_pressed(self, event: Button.Pressed):
        self.install() if event.button.id == 'install' else self.test()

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
            self.query_one('#message', Static).update('Working...')
            self._work(job, args)
        return run

    @work(thread=True)
    def _work(self, job, args):
        try:
            job(self, *args)
        finally:
            self.busy = False

    @alone
    def look(self):
        where, online = self.find()
        if not online:
            self.say('Robot not found. Is it on, and connected by cable?')
        else:
            self.say('Enter turns a camera on or off' if where else 'Press Install')

    @alone
    def install(self):
        def job(host):
            if robot.reachable(host):
                with InternalComputer(host, self.password()) as computer:
                    return computer.install()
            return None
        done, problems = self.on_all(job, INTERNAL)
        self.find()
        self.say(*problems or ['Installed. Press Test' if any(done.values())
                               else 'Robot not found. Is it on, and connected by cable?'])

    @alone
    def test(self):
        where, _ = self.find()

        def job(name):
            self.status(name, 'testing...')
            try:
                fps = robot.test_camera(where[name], name, REPO / PICTURES)
            except Exception:
                self.status(name, 'no picture')
                raise
            self.status(name, f'OK, {fps:.0f} fps')
            return fps

        done, problems = self.on_all(job, list(where))
        notes = [f'Pictures saved in {PICTURES}/. Mixed up? Press s.',
                 'Unitree obstacle avoidance is off until the robot restarts.']
        self.say(*problems, *(notes if any(done.values()) else []) or
                 ([] if problems else ['Press Install first']))

    @alone
    def swap(self, camera):
        where, _ = self.find()
        if camera not in where:
            self.say('Press Install first')
            return

        def job(host):
            with InternalComputer(host, self.password()) as computer:
                return computer.swap()
        done, problems = self.on_all(job, [where[camera]])
        self.say(*problems or [f'Swapped {" and ".join(done[where[camera]])}. Press Test'])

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
