#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
import argparse
from pathlib import Path

import numpy as np
import onnx
from onnx import TensorProto, helper, numpy_helper

WIDTH = 640
HEIGHT = 480
RADIUS = 3
CALIBRATION_FRAMES = 12


def main():
    parser = argparse.ArgumentParser(description="Export the Nano ORB Gaussian model and calibration data.")
    parser.add_argument("frames", type=Path, help="Directory of 640x480 P5 frames from the replay dataset")
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    images = sorted(args.frames.glob("*.pgm"))
    if len(images) < CALIBRATION_FRAMES:
        parser.error(f"At least {CALIBRATION_FRAMES} PGM frames are required")

    args.output.mkdir(parents=True, exist_ok=True)
    padded_height = HEIGHT + 2 * RADIUS
    padded_width = WIDTH + 2 * RADIUS
    taps = np.arange(-RADIUS, RADIUS + 1, dtype=np.float64)
    taps = np.exp(-0.5 * (taps / 2.0) ** 2)
    taps /= taps.sum()
    weights = numpy_helper.from_array(np.outer(taps, taps).astype(np.float32)[None, None], "weights")
    graph = helper.make_graph(
        [helper.make_node("Conv", ["input", "weights"], ["output"], kernel_shape=[7, 7])],
        "ORB 7x7 Gaussian sigma 2.0",
        [helper.make_tensor_value_info("input", TensorProto.FLOAT, [1, 1, padded_height, padded_width])],
        [helper.make_tensor_value_info("output", TensorProto.FLOAT, [1, 1, HEIGHT, WIDTH])],
        [weights],
    )
    model = helper.make_model(graph, opset_imports=[helper.make_opsetid("", 11)], ir_version=7)
    onnx.checker.check_model(model)
    onnx.save(model, args.output / "gaussian.onnx")

    with (args.output / "calibration.bin").open("wb") as calibration:
        for index in np.linspace(0, len(images) - 1, CALIBRATION_FRAMES, dtype=int):
            path = images[index]
            magic, size, depth, pixels = path.read_bytes().split(b"\n", 3)
            if (magic != b"P5" or size.split() != [str(WIDTH).encode(), str(HEIGHT).encode()]
                    or depth != b"255" or len(pixels) != WIDTH * HEIGHT):
                raise ValueError(f"{path} must be a 640x480 8-bit P5 replay frame")
            image = np.frombuffer(pixels, np.uint8).reshape(HEIGHT, WIDTH)
            np.pad(image, RADIUS, mode="reflect").astype("<f4").tofile(calibration)


if __name__ == "__main__":
    main()
