#!/usr/bin/env python3
"""Summarize saved camera comparisons with optional YOLO OBB/XYWH truth labels."""
import argparse
import csv
import json
from pathlib import Path

from aubo_thesis_experiments.detection_experiment import summarize
from aubo_thesis_experiments.paired_joints import save_json


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('captures', type=Path)
    parser.add_argument('--labels', type=Path)
    parser.add_argument('--classes', nargs='+', default=(), help='Class names in annotation ID order')
    parser.add_argument('--confidence', type=float, default=.25)
    parser.add_argument('--iou', type=float, default=.50)
    parser.add_argument('--output', type=Path, required=True, help='New report directory')
    args = parser.parse_args()
    try:
        result = summarize(args.captures, args.labels, args.classes, args.confidence, args.iou)
        args.output.mkdir(parents=True, exist_ok=False)
        save_json(args.output / 'summary.json', result)
        for name in ('models', 'per_class', 'per_image'):
            rows = result[name]
            if rows:
                with (args.output / (name + '.csv')).open('x', newline='', encoding='utf-8') as stream:
                    writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
                    writer.writeheader()
                    writer.writerows(rows)
        print(json.dumps(result['models'], indent=2, ensure_ascii=False, allow_nan=False))
    except (OSError, ValueError, KeyError, TypeError) as error:
        parser.exit(2, f'{error}\n')


if __name__ == '__main__':
    main()
