"""Local-time experiment directory names shared by the two workbench pages."""
from datetime import datetime
from itertools import count
from pathlib import Path
import shutil
from tempfile import TemporaryDirectory


def run_path(root, kind):
    """Choose a name without creating a batch before capture or planning succeeds."""
    if kind not in ('detection', 'planning'):
        raise ValueError('未知实验类型 ' + kind)
    stem = datetime.now().strftime(kind + '-%Y%m%d%H%M%S')
    for index in count(1):
        path = Path(root) / (stem if index == 1 else f'{stem}-{index:02d}')
        if not path.exists() and not path.is_symlink():
            return path


def export_run(source, root, kind):
    """Publish only a complete copy. Keep IDs inside existing records unchanged."""
    source, root = Path(source), Path(root)
    if source.resolve() in (root.resolve(), *root.resolve().parents):
        raise ValueError('请将数据保存到原批次之外的目录')
    root.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(dir=root, prefix='.' + kind + '-') as tmp:
        staging = Path(tmp) / 'data'
        shutil.copytree(source, staging)
        destination = run_path(root, kind)
        staging.rename(destination)
    return destination
