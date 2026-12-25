#!/usr/bin/env python3
"""Plan paired AUBO E5 trials or audit saved feedback offline. No robot commands."""

import argparse
import json
from pathlib import Path

from aubo_thesis_experiments.replay import PLAN, analyze, make_schedule, recover_feedback, write_table


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest='command', required=True)
    matrix = commands.add_parser('schedule', help='write a blank paired trial schedule')
    matrix.add_argument('--easy', type=int, default=5)
    matrix.add_argument('--hard', type=int, default=5)
    matrix.add_argument('--repeats', type=int, default=3)
    matrix.add_argument('--seed', type=int, default=42)
    matrix.add_argument('--output', type=Path, required=True)
    recover = commands.add_parser('recover', help='extract a single raw controller log without claiming success')
    recover.add_argument('run', type=Path)
    recover.add_argument('--output', type=Path, required=True)
    audit = commands.add_parser('analyze', help='audit E5 directories from a fixed schedule')
    audit.add_argument('root', type=Path)
    audit.add_argument('--schedule', type=Path, required=True)
    audit.add_argument('--output', type=Path, required=True)
    audit.add_argument('--max-gap', type=float, default=.25, help='coverage tolerance in seconds')
    audit.add_argument('--allow-csv', action='store_true', help='allow feedback.csv if raw log is absent')
    audit.add_argument('--no-plots', action='store_true')
    args = parser.parse_args()
    try:
        if args.command == 'recover':
            info = recover_feedback(args.run.resolve(), args.output)
            print(f"Recovered {info['samples']} samples. Execution success was not inferred.")
            return 0
        if args.command == 'schedule':
            plan = list(make_schedule(args.easy, args.hard, args.repeats, args.seed))
            args.output.parent.mkdir(parents=True, exist_ok=True)
            write_table(args.output, PLAN, plan)
            print(f'{len(plan)} scheduled runs written to {args.output}. No motion requested.')
            return 0
        report = analyze(args.root, args.schedule, args.output, args.max_gap, args.allow_csv,
                         not args.no_plots)
        print(json.dumps(report, ensure_ascii=False, indent=2))
        return 0 if any(m['usable'] for m in report['methods'].values()) else 1
    except (ValueError, OSError, ImportError, TypeError, KeyError, IndexError, AttributeError) as exc:
        parser.exit(2, f'{exc}\n')


if __name__ == '__main__':
    raise SystemExit(main())
