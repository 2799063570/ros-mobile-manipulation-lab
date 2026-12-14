#!/usr/bin/env python3
"""Start one real sorting session, coalescing only repeated XML-RPC poll errors on stdout."""
import argparse
import datetime
import json
import os
from pathlib import Path
import re
import signal
import socket
import struct
import sys
import time

POLL_ERROR = b'Error in XmlRpcDispatch::work: error in poll (-1).'
CREDENTIALS = struct.Struct('3i')


def process_info(pid):
    folder = Path('/proc') / str(pid)
    result = {'pid': pid}
    try:
        result['process'] = (folder / 'comm').read_text().strip()
        result['fd_count'] = len(os.listdir(folder / 'fd'))
        result['fd_limit'] = next(line.split()[3] for line in
                                  (folder / 'limits').read_text().splitlines()
                                  if line.startswith('Max open files'))
    except (OSError, StopIteration, UnicodeError, IndexError):
        pass  # A node can exit before its last diagnostic is read.
    return result


class PollSummary:
    def __init__(self, output, path):
        self.output = output
        self.path = path
        self.counts = {}

    def write(self, pid, line, now):
        if line.rstrip(b'\r\n') != POLL_ERROR:
            self.output.write(line)
            return
        if pid not in self.counts:
            self.counts[pid] = [0, now, 0]
        status = self.counts[pid]
        status[0] += 1
        if status[0] == 1 or now - status[1] >= 10:
            self.report(pid, now)

    def report(self, pid, now):
        count, _, previous = self.counts[pid]
        if count == previous:
            return
        self.counts[pid] = [count, now, count]
        info = process_info(pid)
        info.update(time=datetime.datetime.now().astimezone().isoformat(timespec='seconds'),
                    total=count, new=count-previous, error=POLL_ERROR.decode())
        prefix = '[{} pid={} ×{}] '.format(info.get('process', 'ROS'), pid, count)
        self.output.write(prefix.encode() + POLL_ERROR + b'\n')
        try:
            with self.path.open('a', encoding='utf-8') as stream:
                stream.write(json.dumps(info, ensure_ascii=False) + '\n')
        except OSError as exc:
            self.output.write(('Cannot save XML-RPC diagnostics: %s\n' % exc).encode())

    def finish(self):
        for pid in self.counts:
            self.report(pid, time.monotonic())


def relay(reader, summary):
    # Linux supplies the actual writer PID even when all nodes inherit fd 1.
    pending = b''
    previous = None
    while True:
        data, control, _, _ = reader.recvmsg(65536, socket.CMSG_SPACE(CREDENTIALS.size))
        if not data:
            break
        pid = next((CREDENTIALS.unpack(value)[0] for level, kind, value in control
                    if level == socket.SOL_SOCKET and kind == socket.SCM_CREDENTIALS), 0)
        if pid != previous and pending:
            summary.output.write(pending)
            pending = b''
        previous = pid
        lines = (pending + data).split(b'\n')
        pending = lines.pop()
        for line in lines:
            summary.write(pid, line + b'\n', time.monotonic())
        # Don't delay partial progress output or unrelated diagnostics.
        if pending and not (POLL_ERROR+b'\r').startswith(pending):
            summary.output.write(pending)
            pending = b''
        summary.output.flush()
    if pending:
        summary.output.write(pending)
    summary.finish()
    summary.output.flush()


def launch(command, path):
    reader, writer = socket.socketpair()
    reader.setsockopt(socket.SOL_SOCKET, socket.SO_PASSCRED, 1)
    if os.fork() == 0:
        writer.close()
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
        with reader:
            relay(reader, PollSummary(sys.stdout.buffer, path))
        os._exit(0)
    reader.close()
    # Keep roslaunch as the foreground process. It owns shutdown and child signals.
    os.dup2(writer.fileno(), 1)
    writer.close()
    os.environ["PYTHONUNBUFFERED"] = "1"
    os.execvp("stdbuf", ["stdbuf", "-oL", *command])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('scene', help='e.g. E4-PILOT or E4-01-near')
    parser.add_argument('--dump-params', action='store_true', help='only expand launch parameters offline')
    parser.add_argument('--full', action='store_true', help='include per-frame data and trajectories')
    args = parser.parse_args()
    if not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_-]*', args.scene):
        parser.error('Use letters, digits, hyphens or underscores for scene ID')
    run = args.scene + datetime.datetime.now().strftime('_%Y%m%d_%H%M%S')
    folder = Path.home() / 'aubo_experiments' / 'sorting' / run
    command = ['roslaunch'] + (['--dump-params'] if args.dump_params else [])
    command += ['aubo_thesis_experiments', 'run_real_experiment.launch', 'run_id:='+run,
                'scene_id:='+args.scene, 'record_mode:='+('full' if args.full else 'compact')]
    if args.dump_params:
        os.execvp(command[0], command)
    folder.mkdir(parents=True, exist_ok=False)
    print('本轮记录', folder, flush=True)
    launch(command, folder / 'xmlrpc_poll.jsonl')


if __name__ == '__main__':
    main()
