"""Algorithm identity is independent of plotting order and visible subsets."""

PROPOSED = '#C52F3E'
BASELINE = '#2166AC'
REFERENCE_LINE = '--'
DATA_LINE = '-'
IMAGE_FORMATS = {'PNG (*.png)': 'png', 'PDF (*.pdf)': 'pdf'}
ALGORITHM_COLORS = {
    'gc_yolo': PROPOSED,
    'nsg': PROPOSED,
    'yolo11n': BASELINE,
    'rrt_connect': BASELINE,
}


def count_shades(method):
    """Fixed tones for 0 through 6+ so equal counts agree across batches."""
    from matplotlib.colors import to_rgb

    rgb = to_rgb(ALGORITHM_COLORS[method])
    return [tuple(1 - weight * (1 - c) for c in rgb) for weight in (.12, .32, .55, .80)] + [
        tuple(weight * c for c in rgb) for weight in (1., .78, .56)]
