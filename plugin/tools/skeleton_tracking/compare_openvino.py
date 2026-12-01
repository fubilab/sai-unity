"""Model check: are the skeleton joints from the OAK (MoveNet blob, native crop + input) the same as MoveNet run with
OpenVINO on the CPU on the same frames and crops? Also tells which colour order the OAK pipeline effectively feeds.

Runs on the ARML (needs numpy and openvino, e.g. PYTHONPATH=/media/fubilab/nvmedrive/posebench/pylib).
Usage: python3 compare_openvino.py <color.raw> <skeleton.jsonl> <movenet_singlepose_lightning_FP32.xml> [every]
  color.raw: frames recorded by main_depthai (RECORD_COLOR=1), skeleton.jsonl: SAI_SKELETON_LOG of the same run.
Prints, for OpenVINO fed with RGB and with BGR, the mean and 90th percentile distance (normalised image units) between
the joints of both (joints with a score >= 0.3 in both) and the mean score difference.
"""
import json
import struct
import sys

import numpy as np
import openvino as ov

HEADER = struct.Struct("<qddiiii")  # sequence, device time, host time, width, height, data size, reserved
SIZE = 192


def read_frames(path, wanted):
    frames = {}
    with open(path, "rb") as f:
        while True:
            header = f.read(HEADER.size)
            if len(header) < HEADER.size:
                break
            sequence, _, _, width, height, size, _ = HEADER.unpack(header)
            data = f.read(size)
            if sequence in wanted:
                frames[sequence] = np.frombuffer(data, np.uint8).reshape(3, height, width)
    return frames


def make_input(planar_rgb, crop, bgr):
    """Same as makeSkeletonInput (nearest neighbour, zeros outside), as HWC float for the IR model"""
    _, height, width = planar_rgb.shape
    x0, y0, side = crop
    scale = side / SIZE
    out = np.zeros((SIZE, SIZE, 3), np.float32)
    ys = np.floor(y0 + (np.arange(SIZE) + 0.5) * scale).astype(int)
    xs = np.floor(x0 + (np.arange(SIZE) + 0.5) * scale).astype(int)
    valid_y = (ys >= 0) & (ys < height)
    valid_x = (xs >= 0) & (xs < width)
    planes = [2, 1, 0] if bgr else [0, 1, 2]
    for channel, plane in enumerate(planes):
        image = planar_rgb[plane]
        block = image[np.ix_(ys[valid_y], xs[valid_x])]
        out[np.ix_(np.where(valid_y)[0], np.where(valid_x)[0], [channel])] = block[..., None]
    return out[None]


def decode(raw, crop, width, height):
    raw = raw.reshape(17, 3)
    x0, y0, side = crop
    return np.stack([(x0 + raw[:, 1] * side) / width, (y0 + raw[:, 0] * side) / height, raw[:, 2]], axis=1)


def main():
    color_path, log_path, model_path = sys.argv[1:4]
    every = int(sys.argv[4]) if len(sys.argv) > 4 else 10
    rows = [json.loads(line) for line in open(log_path) if line.startswith("{\"seq\"")]
    rows = [r for r in rows if r["person"] == 1][::every]
    frames = read_frames(color_path, {r["seq"] for r in rows})
    model = ov.Core().compile_model(model_path, "CPU")
    for bgr in (False, True):
        distances, score_diffs = [], []
        for r in rows:
            frame = frames.get(r["seq"])
            if frame is None:
                continue
            _, height, width = frame.shape
            crop = r["crop"]
            result = model(make_input(frame, crop, bgr))
            reference = decode(np.asarray(list(result.values())[0]), crop, width, height)
            native = np.asarray(r["joints"]).reshape(17, 3)
            both = (native[:, 2] >= 0.3) & (reference[:, 2] >= 0.3)
            distances.extend(np.hypot(*(native[both, :2] - reference[both, :2]).T))
            score_diffs.extend(np.abs(native[:, 2] - reference[:, 2]))
        distances = np.asarray(distances)
        print(f"OpenVINO fed {'BGR' if bgr else 'RGB'}: {len(rows)} results, {len(distances)} joints, "
              f"distance mean {distances.mean():.4f} p90 {np.percentile(distances, 90):.4f}, "
              f"score diff mean {np.mean(score_diffs):.3f}")


if __name__ == "__main__":
    main()
