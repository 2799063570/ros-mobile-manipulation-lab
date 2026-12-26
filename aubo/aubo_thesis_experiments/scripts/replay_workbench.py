#!/usr/bin/env python3
"""AUBO replay workbench. Use --offline without any ROS dependencies."""
import argparse
from pathlib import Path
import sys


def main():
    if '--offline' in sys.argv:
        parser = argparse.ArgumentParser(description=__doc__)
        parser.add_argument('--offline', action='store_true')
        parser.add_argument('--batch', type=Path)
        args = parser.parse_args()
        source = Path(__file__).resolve().parents[1] / 'src'
        if (source / 'aubo_thesis_experiments' / 'replay_ui.py').is_file():
            sys.path.insert(0, str(source))
        from aubo_thesis_experiments.replay_ui import ReviewWindow, W
        app = W.QApplication([sys.argv[0]])
        window = ReviewWindow(Path.home() / 'aubo_experiments' / 'replay')
        if args.batch:
            window.load_batch(args.batch.expanduser())
        window.show()
        return app.exec_()
    from aubo_thesis_experiments.replay_live import run
    return run()


if __name__ == '__main__':
    raise SystemExit(main())
