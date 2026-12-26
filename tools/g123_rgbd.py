"""Bottle detection and localization for the fixed tabletop RGB-D camera."""
import argparse
import contextlib
import json
import select
import subprocess
import sys
from pathlib import Path
from time import perf_counter

# A prior from the reused bottle asset, scaled uniformly for the vision fixture.
BOTTLE_HEIGHT_M = 0.35
TABLE_TOP_M = 0.795
PREGRASP_ABOVE_CAP_M = 0.08


class BottleDetector:
    """Run the existing Ultralytics environment in a local subprocess."""

    def __init__(self, python, weights):
        self.command = [str(python), "-u", str(Path(__file__).resolve()), str(weights)]

    def __enter__(self):
        self.process = subprocess.Popen(self.command, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                        text=True, bufsize=1)
        return self

    def __exit__(self, *_):
        self.process.stdin.close()
        try:
            self.process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            self.process.kill()
            self.process.wait()
        self.process.stdout.close()

    def detect(self, image):
        self.process.stdin.write(json.dumps(str(image.resolve())) + "\n")
        self.process.stdin.flush()
        if not select.select([self.process.stdout], [], [], 60)[0]:
            raise RuntimeError("Bottle detector timed out")
        reply = self.process.stdout.readline()
        if not reply:
            raise RuntimeError("Bottle detector exited before replying")
        return json.loads(reply)


def localize(camera, box):
    """Find the cap axis in a detector crop using calibrated optical depth."""
    import cv2
    import torch
    from isaaclab.utils.math import transform_points

    data = camera.data
    depth = data.output["distance_to_image_plane"].torch[0].squeeze(-1)
    height, width = depth.shape
    x1, y1, x2, y2 = map(round, box)
    # The cap of this upright fixture is in the upper half of a full
    # detection. Trim the sides to exclude the adjacent ready hand.
    trim = round((x2 - x1) * 0.18)
    x1, x2 = max(0, x1 + trim), min(width, x2 - trim)
    y1, y2 = max(0, y1 - 6), min(height, (y1 + y2) // 2)
    if x2 - x1 < 2 or y2 - y1 < 2:
        raise ValueError("Bottle detection is outside the RGB-D frame")
    crop = depth[y1:y2, x1:x2]
    valid = torch.isfinite(crop) & (crop > 0)
    v, u = torch.where(valid)
    if len(u) < 32:
        raise ValueError("Insufficient valid bottle depth")
    pixels = torch.stack((u + x1, v + y1), dim=-1).float().cpu().numpy()
    intrinsics = data.intrinsic_matrices.torch[0].cpu().numpy()
    # The installed IsaacLab unproject_depth prepends its homogeneous 1.
    # Use OpenCV's calibrated pixel-to-ray transform in the optical convention.
    normalized = cv2.undistortPoints(pixels[:, None], intrinsics, None)[:, 0]
    ray_xy = torch.as_tensor(normalized, device=crop.device)
    z = crop[valid].unsqueeze(-1)
    points = torch.cat((ray_xy * z, z), dim=-1)
    world = transform_points(points, data.pos_w.torch[0], data.quat_w_ros.torch[0])
    # The fixed tabletop workspace rejects the table and distant background.
    # The interval bounds the upright fixture's cap height without a scene query.
    expected_cap_z = TABLE_TOP_M + BOTTLE_HEIGHT_M
    upper = world[(world[:, 2] - expected_cap_z).abs() < 0.009]
    if len(upper) < 32:
        raise ValueError("No cap surface in the detector crop")
    # Use the densest horizontal depth slice. A high percentile by itself
    # can select a small number of bright-edge or adjacent-hand returns.
    edges = torch.linspace(expected_cap_z - 0.009, expected_cap_z + 0.009,
                           19, device=world.device)
    counts = torch.histogram(upper[:, 2].cpu(), bins=edges.cpu()).hist
    index = int(counts.argmax())
    plane_z = (edges[index] + edges[index + 1]) / 2
    cap = upper[(upper[:, 2] - plane_z).abs() < 0.0015]
    if len(cap) < 16:
        raise ValueError("Too few cap points for localization")
    top_z = cap[:, 2].median()
    cap_span = torch.quantile(cap[:, :2], 0.95, dim=0) - torch.quantile(cap[:, :2], 0.05, dim=0)
    if not bool(((cap_span > 0.025) & (cap_span < 0.080)).all()):
        raise ValueError(f"Cap span is inconsistent with the known fixture: {cap_span.tolist()} m")
    center = torch.cat((cap[:, :2].mean(0), (top_z - BOTTLE_HEIGHT_M / 2).reshape(1)))
    return center, {"valid_depth_points": len(points), "cap_points": len(cap),
                    "cap_z_m": float(top_z), "cap_xy_span_m": cap_span.tolist(),
                    "intrinsics_px": data.intrinsic_matrices.torch[0].tolist(),
                    "camera_world_position_m": data.pos_w.torch[0].tolist(),
                    "camera_optical_to_world_xyzw": data.quat_w_ros.torch[0].tolist()}


def serve():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("weights", type=Path)
    args = parser.parse_args()
    if not args.weights.is_file():
        parser.error("The detector requires a local checkpoint")
    with contextlib.redirect_stdout(sys.stderr):
        from ultralytics import YOLO
        model = YOLO(str(args.weights))
    bottle = next(index for index, label in model.names.items() if label == "bottle")
    for line in sys.stdin:
        start = perf_counter()
        with contextlib.redirect_stdout(sys.stderr):
            prediction = model.predict(json.loads(line), device=0, imgsz=960,
                                       conf=0.20, classes=[bottle], verbose=False)[0]
        detections = [{"box_xyxy": coords, "confidence": score}
                      for coords, score in zip(prediction.boxes.xyxy.cpu().tolist(),
                                               prediction.boxes.conf.cpu().tolist())]
        detections.sort(key=lambda detection: detection["confidence"], reverse=True)
        print(json.dumps({"detections": detections,
                          "detector_ms": (perf_counter() - start) * 1000}), flush=True)


if __name__ == "__main__":
    serve()
