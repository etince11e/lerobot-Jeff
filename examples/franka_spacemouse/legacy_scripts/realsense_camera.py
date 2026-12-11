# Use of a RealSense camera to display on the computer's screen and, when an
# output path is given, record the colour stream:
#   python realsense_camera.py              # display only
#   python realsense_camera.py out.mp4      # display and record

import sys

import cv2
import numpy as np
import pyrealsense2 as rs

WIDTH, HEIGHT, FPS = 640, 480, 30

output_path = sys.argv[1] if len(sys.argv) > 1 else None

pipe = rs.pipeline()
cfg = rs.config()

cfg.enable_stream(rs.stream.color, WIDTH, HEIGHT, rs.format.bgr8, FPS)
cfg.enable_stream(rs.stream.depth, WIDTH, HEIGHT, rs.format.z16, FPS)

pipe.start(cfg)

# The depth and colour sensors have different viewpoints: map depth onto the colour image.
align = rs.align(rs.stream.color)

writer = None
if output_path is not None:
    fourcc = cv2.VideoWriter_fourcc(*"mp4v")
    writer = cv2.VideoWriter(output_path, fourcc, FPS, (WIDTH, HEIGHT))
    if not writer.isOpened():
        pipe.stop()
        raise RuntimeError(f"Could not open {output_path} for writing")

try:
    while True:
        frames = align.process(pipe.wait_for_frames())
        depth_frame = frames.get_depth_frame()
        color_frame = frames.get_color_frame()
        if not depth_frame or not color_frame:
            continue

        depth_image = np.asanyarray(depth_frame.get_data())
        color_image = np.asanyarray(color_frame.get_data())
        depth_cm = cv2.applyColorMap(cv2.convertScaleAbs(depth_image, alpha=0.5), cv2.COLORMAP_JET)

        if writer is not None:
            writer.write(color_image)

        cv2.imshow("rgb", color_image)
        cv2.imshow("depth", depth_cm)

        if cv2.waitKey(1) == ord("q"):
            break
finally:
    pipe.stop()
    if writer is not None:
        writer.release()
    cv2.destroyAllWindows()
