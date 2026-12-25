"""D435i stream profiles shared by the real sorting launch and the local rqt panel."""
import os
from pathlib import Path
import sys
import tempfile

# RGB width/height, native depth width/height. The driver aligns depth to RGB.
PROFILES = {
    '640x480': (640, 480, 640, 480),
    '1280x720': (1280, 720, 1280, 720),
    '1920x1080': (1920, 1080, 1280, 720),
}
STREAM_KEYS = ('color_width', 'color_height', 'depth_width', 'depth_height')


def profile_path():
    return Path(os.environ.get('ROS_HOME') or Path.home() / '.ros') / 'aubo_sorting' / 'camera_resolution'


def read_profile():
    try:
        name = profile_path().read_text(encoding='ascii').strip()
    except (OSError, UnicodeError):
        name = ''
    return name if name in PROFILES else '640x480'


def save_profile(name):
    if name not in PROFILES:
        raise ValueError('Unsupported RGB-D profile')
    path = profile_path()
    path.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.NamedTemporaryFile(dir=str(path.parent), delete=False, mode='w') as out:
        out.write(name + '\n')
    try:
        os.replace(out.name, str(path))
    finally:
        if os.path.exists(out.name):
            os.unlink(out.name)


if __name__ == '__main__':
    print(PROFILES[read_profile()][STREAM_KEYS.index(sys.argv[1])])
