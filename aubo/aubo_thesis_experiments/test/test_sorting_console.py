import importlib.util
import io
import json
import os
from pathlib import Path
import socket
from tempfile import TemporaryDirectory
import unittest

spec = importlib.util.spec_from_file_location('sorting_console', Path(__file__).resolve().parents[1]/'scripts/sorting_console.py')
console = importlib.util.module_from_spec(spec)
spec.loader.exec_module(console)


class ConsoleTest(unittest.TestCase):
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
