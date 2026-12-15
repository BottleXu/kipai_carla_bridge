"""
Start, stop and watch shell commands for the spawn pose GUI (no ROS; standard library and psutil).

Each command runs in `bash -c` on its own pty and session, so its output can be shown and the whole
process group (ros2 launch and its nodes) can be stopped like Ctrl+C in a terminal: SIGINT first, so
the bridge can destroy its actors and restore asynchronous mode, then SIGTERM and SIGKILL.
Processes matching a command's pattern that this runner did not start are reported as external.
"""

import collections
import fcntl
import os
import pty
import re
import signal
import struct
import subprocess
import termios
import threading
import time

import psutil

OFF = 'off'
STARTING = 'starting'
RUNNING = 'running'
STOPPING = 'stopping'
FAILED = 'failed'

ANSI_RE = re.compile(r'\x1b\[[0-?]*[ -/]*[@-~]|\x1b\][^\x07\x1b]*(\x07|\x1b\\)|\x1b[()][A-Za-z0-9]')
LOG_MAX_LINES = 3000


def workspace_setup():
    """install/setup.bash of the colcon workspace this module is installed in (or None)."""
    path = os.path.dirname(os.path.abspath(__file__))
    while True:
        for candidate in (os.path.join(path, 'setup.bash'), os.path.join(path, 'install', 'setup.bash')):
            if os.path.basename(os.path.dirname(candidate)) == 'install' and os.path.isfile(candidate):
                return candidate
        parent = os.path.dirname(path)
        if parent == path:
            return None
        path = parent


class CommandSpec:
    """
    match/exclude: regexes on the command line of processes to report as externally running.
    one_shot: the command ends by itself; otherwise ending without a stop request is a failure, also
    with exit 0 (ros2 launch exits 0 when its node died).
    """

    def __init__(self, match=None, exclude=None, startup_sec=3.0, one_shot=False):
        self.match = re.compile(match) if match else None
        self.exclude = re.compile(exclude) if exclude else None
        self.startup_sec = startup_sec
        self.one_shot = one_shot

    def matches(self, cmdline):
        return (self.match is not None and self.match.search(cmdline) is not None
                and (self.exclude is None or self.exclude.search(cmdline) is None))


class _Runtime:

    def __init__(self):
        self.state = OFF
        self.proc = None
        self.command = ''
        self.started_at = 0.0
        self.stop_requested = False
        self.exit_code = None
        self.message = ''
        self.external_pids = []
        self.log = collections.deque(maxlen=LOG_MAX_LINES)
        self.log_version = 0
        self.partial = ''

    def owned(self):
        return self.proc is not None and self.proc.poll() is None


class ProcessRunner:

    def __init__(self, specs, stop_timeout=10.0, poll_interval=1.0, ros_setup='/opt/ros/humble/setup.bash'):
        self.specs = dict(specs)
        self.stop_timeout = stop_timeout
        self.poll_interval = poll_interval
        self.ros_setup = ros_setup
        self.workspace_setup = workspace_setup()
        self._lock = threading.RLock()
        self._rt = {cid: _Runtime() for cid in self.specs}
        self._closing = threading.Event()
        self._poller = threading.Thread(target=self._poll_loop, daemon=True)
        self._poller.start()

    # ------------------------------------------------------------------ public
    def snapshot(self):
        with self._lock:
            return {cid: {
                'state': rt.state, 'pid': rt.proc.pid if rt.owned() else None, 'owned': rt.owned(),
                'external_pids': list(rt.external_pids), 'exit_code': rt.exit_code, 'message': rt.message,
                'log_version': rt.log_version, 'command': rt.command,
            } for cid, rt in self._rt.items()}

    def log_text(self, cid):
        with self._lock:
            rt = self._rt[cid]
            lines = list(rt.log)
            if rt.partial:
                lines.append(rt.partial)
            return '\n'.join(lines)

    def clear_log(self, cid):
        with self._lock:
            rt = self._rt[cid]
            rt.log.clear()
            rt.partial = ''
            rt.log_version += 1

    def is_active(self, cid):
        with self._lock:
            return self._rt[cid].state in (STARTING, RUNNING, STOPPING)

    def owned_count(self):
        with self._lock:
            return sum(1 for rt in self._rt.values() if rt.owned())

    def start(self, cid, command):
        with self._lock:
            rt = self._rt[cid]
            if rt.state in (STARTING, RUNNING, STOPPING):
                return
        master, slave = pty.openpty()
        fcntl.ioctl(slave, termios.TIOCSWINSZ, struct.pack('HHHH', 50, 200, 0, 0))
        try:
            proc = subprocess.Popen(['bash', '-c', self._script(command)], env=self._env(),
                                    stdin=slave, stdout=slave, stderr=slave,
                                    start_new_session=True, close_fds=True)
        except OSError as e:
            os.close(master)
            os.close(slave)
            with self._lock:
                rt.state, rt.exit_code, rt.message = FAILED, None, '실행 실패: {}'.format(e)
            self._note(cid, rt.message)
            return
        os.close(slave)
        with self._lock:
            rt.proc = proc
            rt.command = command
            rt.external_pids = []
            rt.started_at = time.time()
            rt.stop_requested = False
            rt.exit_code = None
            rt.message = ''
            rt.state = STARTING
            threading.Thread(target=self._reader, args=(cid, proc, master), daemon=True).start()
        self._note(cid, '시작 (pid {}): {}'.format(proc.pid, command))

    def stop(self, cid, wait=False):
        with self._lock:
            rt = self._rt[cid]
            if not rt.owned() and not rt.external_pids:
                if rt.state != STOPPING:
                    rt.state, rt.message = OFF, ''
                return
            if rt.state == STOPPING and not wait:
                return
            rt.state = STOPPING
            rt.stop_requested = True
        thread = threading.Thread(target=self._do_stop, args=(cid,), daemon=True)
        thread.start()
        if wait:
            thread.join()

    def stop_all(self, owned_only=False, wait=False):
        threads = []
        for cid in self.specs:
            with self._lock:
                owned = self._rt[cid].owned()
            if owned_only and not owned:
                continue
            thread = threading.Thread(target=self.stop, args=(cid, True), daemon=True)
            thread.start()
            threads.append(thread)
        if wait:
            for thread in threads:
                thread.join(self.stop_timeout + 15.0)

    def shutdown(self):
        self.stop_all(owned_only=True, wait=True)
        self._closing.set()

    def note(self, cid, text):
        """Add a GUI line to the log of a command."""
        self._note(cid, text)

    def run_once(self, cid, command, timeout=20.0, on_done=None):
        """
        Run a short helper command (e.g. ros2 param load to the running node of cid) in the background,
        with its output in the log of cid. on_done runs afterwards in that thread.
        """
        def work():
            self._note(cid, '실행: {}'.format(command))
            try:
                result = subprocess.run(['bash', '-c', self._script(command)], env=self._env(),
                                        stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
                                        timeout=timeout, check=False)
                for line in ANSI_RE.sub('', result.stdout).splitlines():
                    if line.strip():
                        self._note(cid, line)
                if result.returncode != 0:
                    self._note(cid, '실패 (종료 코드 {}): {}'.format(result.returncode, command))
            except (OSError, subprocess.TimeoutExpired) as e:
                self._note(cid, '실패: {}'.format(e))
            finally:
                if on_done is not None:
                    try:
                        on_done()
                    except OSError:
                        pass

        threading.Thread(target=work, daemon=True).start()

    # --------------------------------------------------------------- internals
    def _env(self):
        env = os.environ.copy()
        env['PYTHONUNBUFFERED'] = '1'
        env['RCUTILS_COLORIZED_OUTPUT'] = '0'
        env.setdefault('TERM', 'xterm')
        return env

    def _script(self, command):
        # Always source the workspace overlay when known so newly built packages
        # (e.g. point_cloud_transport_*) appear even if the GUI inherited a stale ROS env.
        lines = []
        if not os.environ.get('ROS_DISTRO'):
            lines.append('source {}'.format(self.ros_setup))
        if self.workspace_setup:
            lines.append('source {}'.format(self.workspace_setup))
        lines.append(command)
        return '\n'.join(lines)

    def _note(self, cid, text):
        with self._lock:
            rt = self._rt[cid]
            rt.log.append('[GUI {}] {}'.format(time.strftime('%H:%M:%S'), text))
            rt.log_version += 1

    def _append_log(self, rt, text):
        text = ANSI_RE.sub('', text).replace('\r\n', '\n').replace('\r', '\n')
        parts = (rt.partial + text).split('\n')
        rt.partial = parts.pop()
        if len(rt.partial) > 4000:
            parts.append(rt.partial)
            rt.partial = ''
        if parts:
            rt.log.extend(parts)
            rt.log_version += 1

    def _reader(self, cid, proc, master):
        while True:
            try:
                data = os.read(master, 4096)
            except OSError:
                break
            if not data:
                break
            with self._lock:
                self._append_log(self._rt[cid], data.decode('utf-8', errors='replace'))
        code = proc.wait()
        try:
            os.close(master)
        except OSError:
            pass
        with self._lock:
            rt = self._rt[cid]
            if rt.proc is not proc:
                return
            rt.exit_code = code
            if rt.partial:
                rt.log.append(rt.partial)
                rt.partial = ''
            if rt.stop_requested:
                rt.state, rt.message = OFF, ''
            elif code == 0 and self.specs[cid].one_shot:
                rt.state, rt.message = OFF, '완료 (exit 0)'
            elif code == 0:
                rt.state, rt.message = FAILED, '스스로 종료됨 (exit 0, 로그 확인)'
            else:
                rt.state, rt.message = FAILED, '비정상 종료 (exit {})'.format(code)
        self._note(cid, '프로세스 종료 (exit {})'.format(code))

    @staticmethod
    def _signal_tree(pids, sig):
        for pid in pids:
            try:
                proc = psutil.Process(pid)
                targets = proc.children(recursive=True) + [proc]
            except psutil.Error:
                continue
            for target in targets:
                try:
                    target.send_signal(sig)
                except psutil.Error:
                    pass

    @staticmethod
    def _alive(pgid, pids):
        if pgid is not None:
            try:
                os.killpg(pgid, 0)
                return True
            except OSError:
                pass
        return any(psutil.pid_exists(pid) for pid in pids)

    def _do_stop(self, cid):
        with self._lock:
            rt = self._rt[cid]
            proc = rt.proc if rt.owned() else None
            pgid = proc.pid if proc else None
            external = [] if proc else list(rt.external_pids)
        self._note(cid, '종료 요청' + ('' if proc else ' (외부 pid {})'.format(', '.join(map(str, external)))))
        for sig, timeout in ((signal.SIGINT, self.stop_timeout), (signal.SIGTERM, 3.0), (signal.SIGKILL, 0.0)):
            if pgid is not None:
                try:
                    os.killpg(pgid, sig)
                except OSError:
                    pass
            self._signal_tree(external, sig)
            deadline = time.time() + timeout
            while time.time() < deadline and self._alive(pgid, external):
                time.sleep(0.1)
            if not self._alive(pgid, external):
                break
            self._note(cid, '{}초 안에 끝나지 않아 다음 시그널을 보냅니다'.format(timeout))
        if proc is not None:
            try:
                proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                pass
        with self._lock:
            rt = self._rt[cid]
            rt.external_pids = []
            rt.state, rt.message = OFF, ''
        self._note(cid, '종료 완료')

    def _scan(self):
        me = os.getpid()
        protected = {me}
        try:
            protected.update(p.pid for p in psutil.Process(me).parents())
        except psutil.Error:
            pass
        with self._lock:
            owned_pgids = {rt.proc.pid for rt in self._rt.values() if rt.owned()}
        result = []
        for proc in psutil.process_iter(['pid', 'cmdline']):
            try:
                pid, cmd = proc.info['pid'], proc.info['cmdline']
                if pid in protected or not cmd or os.getpgid(pid) in owned_pgids:
                    continue
            except (psutil.Error, OSError):
                continue
            result.append((pid, ' '.join(cmd)))
        return result

    def _poll_loop(self):
        while not self._closing.is_set():
            procs = self._scan()
            now = time.time()
            with self._lock:
                for cid, spec in self.specs.items():
                    rt = self._rt[cid]
                    owned = rt.owned()
                    rt.external_pids = [] if owned else [pid for pid, cmd in procs if spec.matches(cmd)]
                    if rt.state == STOPPING:
                        continue
                    if owned:
                        if rt.state == STARTING and now - rt.started_at >= spec.startup_sec:
                            rt.state, rt.message = RUNNING, ''
                    elif rt.external_pids:
                        if rt.state != RUNNING:
                            rt.state, rt.message = RUNNING, '외부에서 실행됨'
                    elif rt.state in (RUNNING, STARTING):
                        rt.state, rt.message = OFF, ''
            self._closing.wait(self.poll_interval)
