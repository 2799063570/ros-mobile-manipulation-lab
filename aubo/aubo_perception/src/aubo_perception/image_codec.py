"""ROS image conversion without the cv_bridge binary dependency."""
import numpy as np
from sensor_msgs.msg import Image


def image_message_to_bgr(message: Image) -> np.ndarray:
    """直接解码常见 8 位图像，避免 ROS 与 Conda 的 OpenCV ABI 冲突。"""
    if message.width <= 0 or message.height <= 0:
        raise ValueError("image width and height must be positive")
    encoding = message.encoding.lower()
    channel_counts = {
        "bgr8": 3,
        "rgb8": 3,
        "bgra8": 4,
        "rgba8": 4,
        "mono8": 1,
        "8uc1": 1,
        "8uc3": 3,
        "8uc4": 4,
    }
    if encoding not in channel_counts:
        raise ValueError("unsupported image encoding: {}".format(message.encoding))
    channels = channel_counts[encoding]
    packed_width = message.width * channels
    if message.step < packed_width:
        raise ValueError("image step is smaller than its packed row width")

    flat = np.frombuffer(message.data, dtype=np.uint8)
    required = message.height * message.step
    if flat.size < required:
        raise ValueError("image data is shorter than height * step")
    # step 包含每行的对齐填充；先按步长分行，再剔除填充字节。
    rows = flat[:required].reshape(message.height, message.step)
    image = rows[:, :packed_width].reshape(message.height, message.width, channels)
    if channels == 1:
        image = np.repeat(image, 3, axis=2)
    elif encoding in ("rgb8", "rgba8"):
        image = image[:, :, (2, 1, 0)]
    elif channels == 4:
        image = image[:, :, :3]
    return np.ascontiguousarray(image)


def bgr_to_image_message(image: np.ndarray, source: Image) -> Image:
    output = Image()
    output.header = source.header
    output.height, output.width = image.shape[:2]
    output.encoding = "bgr8"
    output.is_bigendian = 0
    output.step = output.width * 3
    output.data = np.ascontiguousarray(image, dtype=np.uint8).tobytes()
    return output
