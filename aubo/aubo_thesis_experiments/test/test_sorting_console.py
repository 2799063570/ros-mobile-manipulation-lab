import importlib.util
import io
import json
import os
from pathlib import Path
import socket
import subprocess
import sys
from tempfile import TemporaryDirectory
import unittest

spec = importlib.util.spec_from_file_location('sorting_console', Path(__file__).resolve().parents[1]/'scripts/sorting_console.py')
console = importlib.util.module_from_spec(spec)
spec.loader.exec_module(console)


class ConsoleTest(unittest.TestCase):
    def test_filter_only_exact_ompl_info_banner(self):
        out = io.BytesIO()
        summary = console.PollSummary(out, None)
        banner = b'[INFO] [1797754919.485358203]: ==========hello world! my OMPL planner modify first test==========\n'
        warning = banner.replace(b'INFO', b'WARN')
        summary.write(1, banner, 1)
        summary.write(1, b'\x1b[0m'+banner.rstrip()+b'\x1b[0m\n', 2)
        summary.write(1, warning, 3)
        summary.write(1, b'[INFO] [1.1]: ParallelPlan::solve()\n', 4)
        self.assertEqual(out.getvalue(), warning+b'[INFO] [1.1]: ParallelPlan::solve()\n')

    def test_relay_drains_after_parent_exit_even_if_writer_remains_open(self):
        with TemporaryDirectory() as tmp:
            reader, writer = socket.socketpair()
            with reader, writer:
                out = io.BytesIO()
                reader.settimeout(2)
                writer.sendall(b'final diagnostic\n')
                console.relay(reader, console.PollSummary(out, Path(tmp)/'log'), source_pid=-1)
                self.assertEqual(out.getvalue(), b'final diagnostic\n')

    def test_launch_prefix_keeps_node_exit_code_and_other_errors(self):
        with TemporaryDirectory() as tmp:
            path = Path(tmp)
            code = ("import sys; print('Error in XmlRpcDispatch::work: error in poll (-1).\\n'*10, end=''); "
                    "print('PATH_TOLERANCE_VIOLATED'); print('stop', file=sys.stderr); sys.exit(7)")
            proc = subprocess.run([sys.executable, console.__file__, '--node', sys.executable,
                                   '-c', code, '__name:=test_node', '__log:='+str(path/'node.log')],
                                  capture_output=True, timeout=10)
            self.assertEqual(proc.returncode, 7)
            self.assertEqual(proc.stdout.count(console.POLL_ERROR), 2)
            self.assertIn(b'PATH_TOLERANCE_VIOLATED', proc.stdout)
            self.assertEqual(proc.stderr, b'stop\n')
            rows = (path/'xmlrpc_poll.jsonl').read_text().splitlines()
            self.assertEqual(json.loads(rows[-1])['node'], 'test_node')
            self.assertEqual(json.loads(rows[-1])['total'], 10)

    def test_separate_sources_retains_first_periodic_and_final_counts(self):
        with TemporaryDirectory() as tmp:
            out = io.BytesIO()
            path = Path(tmp)/'diagnostics'
            summary = console.PollSummary(out, path)
            for pid, t in [(1,0),(1,1),(2,2),(1,10),(1,11)]:
                summary.write(pid, console.POLL_ERROR+b'\n', t)
            summary.finish()
            rows = [json.loads(line) for line in path.read_text().splitlines()]
            self.assertEqual([(r['pid'],r['total']) for r in rows], [(1,1),(2,1),(1,3),(1,4)])

    def test_real_credentials_and_other_diagnostics(self):
        with TemporaryDirectory() as tmp:
            reader, writer = socket.socketpair()
            with reader, writer:
                reader.setsockopt(socket.SOL_SOCKET, socket.SO_PASSCRED, 1)
                error = console.POLL_ERROR+b'\n'
                other = b'ERROR motion\n' + error.replace(b'-1', b'-2') + b'WARN incomplete'
                writer.sendall(10*error + other)
                writer.shutdown(socket.SHUT_WR)
                path = Path(tmp)/'diagnostics'
                out = io.BytesIO()
                console.relay(reader,console.PollSummary(out,path))
                self.assertIn(other, out.getvalue())
                self.assertEqual(out.getvalue().count(error), 2)
                last = json.loads(path.read_text().splitlines()[-1])
                self.assertEqual((last['pid'],last['total']), (os.getpid(),10))
