#!/usr/bin/env python3
"""D435i depth -> depth-student frames for rl_real_go2 (model_forward_mode: obs_history_depth).

Runs on the Go2 (ROS 2 Foxy, Python 3.8). Subscribes to the RealSense depth stream (NOT the depth aligned to colour,
which has the narrower RGB field of view), resamples it onto the simulated camera the student was trained with, applies
the student's depth encoding, and sends each frame to rl_real_go2 over loopback UDP.

Simulated camera (quadjump add_depth_camera; measured from Isaac renders, 2026-12-18):
  87 x 58 px, z-depth (distance to the image plane), square pixels fx = fy = 87 / (2 tan 43.5 deg) = 45.84,
  principal point at the image centre: 87 deg horizontal x 64.6 deg vertical field of view. (The configured 58 deg
  vertical aperture is ignored by the renderer.) Row 0 is the top of the image, column 0 the camera's left.
Encoding (quadjump student.normalize_depth, mode "inverse"): NEAR / clip(d, NEAR, 10) - 0.5 with NEAR = 0.25 m;
  holes (0), NaN and anything beyond 10 m read as 10 m (-0.475).

Target pixels outside the real camera's field of view (a D435 at 848 x 480 covers about 87 x 56.5 deg, so the top and
bottom ~4 rows) copy the nearest edge pixel by default (--outside edge): the bottom rows show the ground just ahead,
and a "10 m" band there would look like a drop.

  source /opt/ros/foxy/setup.bash
  python3 scripts/depth_sender_d435i.py                      # stream to rl_real_go2 on 127.0.0.1:5570
  python3 scripts/depth_sender_d435i.py --report_mount       # also print camera pitch / height from the floor
  python3 scripts/depth_sender_d435i.py --selftest           # offline check of the resampling, no ROS needed
"""
import argparse
import math
import socket
import struct
import sys
import time
import warnings

import numpy as np

TARGET_W, TARGET_H = 87, 58
TARGET_F = TARGET_W / (2.0 * math.tan(math.radians(87.0 / 2.0)))  # 45.84 px, square pixels
NEAR, FAR = 0.25, 10.0
HEADER = struct.Struct("<4sB3xIHHq")  # "QDEP", version, sequence, height, width, capture CLOCK_MONOTONIC ns
assert HEADER.size == 24


def target_rays():
    """Normalized image-plane coordinates (x right, y down) of the target pixel centres, (H, W) each."""
    x = (np.arange(TARGET_W) + 0.5 - TARGET_W / 2.0) / TARGET_F
    y = (np.arange(TARGET_H) + 0.5 - TARGET_H / 2.0) / TARGET_F
    return np.meshgrid(x, y)


class Resampler:
    """Maps a source depth image (pinhole K, width, height) onto the 87 x 58 target camera.

    Each target pixel takes the median of the valid (> 0) source pixels in a window x window block around the
    source point its centre ray hits (window 1 = nearest neighbour, which is what the simulator does: one ray per
    pixel). The median keeps that behaviour on smooth surfaces and fills isolated holes."""

    def __init__(self, fx, fy, cx, cy, width, height, window=5, outside="edge", rotate180=False):
        xs, ys = target_rays()
        if rotate180:  # camera mounted upside down: target ray (x, y) is source ray (-x, -y)
            xs, ys = -xs, -ys
        u = fx * xs + cx  # ROS camera_info: integer coordinates at pixel centres
        v = fy * ys + cy
        ui = np.rint(u).astype(np.int64)
        vi = np.rint(v).astype(np.int64)
        self.inside = (ui >= 0) & (ui < width) & (vi >= 0) & (vi < height)
        self.outside = outside
        r = window // 2
        off = np.arange(-r, r + 1)
        uu = np.clip(ui[..., None, None] + off[None, None, None, :], 0, width - 1)
        vv = np.clip(vi[..., None, None] + off[None, None, :, None], 0, height - 1)
        self.index = (vv * width + uu).reshape(TARGET_H, TARGET_W, -1)
        self.width, self.height = width, height
        self.coverage = float(self.inside.mean())

    def __call__(self, depth_m):
        """depth_m: (height, width) metres, 0 = no reading -> (58, 87) metres, 0 where nothing is valid."""
        flat = depth_m.reshape(-1)
        block = flat[self.index]  # H, W, window^2
        block = np.where(block > 0.0, block, np.nan)
        with warnings.catch_warnings():  # all-NaN blocks (no reading) are expected: they become 0 = far
            warnings.simplefilter("ignore", RuntimeWarning)
            out = np.nanmedian(block, axis=-1)
        out = np.nan_to_num(out, nan=0.0)
        if self.outside == "far":
            out[~self.inside] = 0.0
        return out.astype(np.float32)


def fill_holes(depth_m, max_run=8):
    """Fill short runs of missing readings (0) along each row of the 87 x 58 image: a run of at most max_run pixels
    takes the farther of its two neighbours (stereo holes sit on the background side of an edge), or its one
    neighbour at the image border. The D435 has a no-reading band at its left edge (the right imager does not see
    it), several pixels wide at hurdle range; the student only saw ~1% isolated holes. Longer runs (sky, out of range)
    stay missing (10 m)."""
    if max_run <= 0:
        return depth_m
    out = depth_m.copy()
    w = out.shape[1]
    for r in range(out.shape[0]):
        row = out[r]
        miss = row <= 0.0
        if not miss.any() or miss.all():
            continue
        c = 0
        while c < w:
            if not miss[c]:
                c += 1
                continue
            e = c
            while e < w and miss[e]:
                e += 1
            if e - c <= max_run:
                left = row[c - 1] if c > 0 else 0.0
                right = row[e] if e < w else 0.0
                row[c:e] = max(left, right)
            c = e
    return out


def normalize(depth_m):
    """quadjump student.normalize_depth(mode="inverse") on a numpy array of metres."""
    d = np.nan_to_num(depth_m, nan=FAR, posinf=FAR, neginf=0.0)
    d = np.where(d <= 0.0, FAR, d)
    return (NEAR / np.clip(d, NEAR, FAR) - 0.5).astype(np.float32)


def image_to_metres(msg):
    enc = msg.encoding.lower()
    if enc in ("16uc1", "mono16"):
        dtype, scale = np.dtype(np.uint16), 1e-3
    elif enc == "32fc1":
        dtype, scale = np.dtype(np.float32), 1.0
    else:
        raise ValueError("unsupported depth encoding %r" % msg.encoding)
    dtype = dtype.newbyteorder(">" if msg.is_bigendian else "<")
    row = np.frombuffer(bytes(msg.data), dtype=dtype).reshape(msg.height, msg.step // dtype.itemsize)
    return row[:, : msg.width].astype(np.float32) * scale


def fit_floor(depth_m, fx, fy, cx, cy, stride=2):
    """Least-squares floor plane through the bottom 30 % of the image, readings 0.2-2.5 m (three outlier-rejection
    passes). Returns (pitch down deg, roll deg, camera height m) or None. The bottom rows only: at a shallow tilt the
    lower half of the image reaches walls and furniture 3-4 m away, which pulled an earlier version (lower half,
    up to 4 m) to 4-5 deg for a camera at 11 deg (2026-12-18)."""
    h, w = depth_m.shape
    vs, us = np.mgrid[int(0.7 * h) : h : stride, 0:w:stride]
    z = depth_m[vs, us]
    ok = (z > 0.2) & (z < 2.5)
    if ok.sum() < 100:
        return None
    z, us, vs = z[ok], us[ok], vs[ok]
    pts = np.stack([(us - cx) / fx * z, (vs - cy) / fy * z, z], 1)  # optical frame: x right, y down, z forward
    keep = np.ones(len(pts), bool)
    for _ in range(3):
        c = pts[keep].mean(0)
        d = pts[keep] - c
        n = np.linalg.eigh(d.T @ d)[1][:, 0]  # smallest-variance direction; 3x3, no N x N SVD (OOM on the Orin)
        if n[1] > 0:  # normal pointing up (-y is up in the optical frame)
            n = -n
        dist = (pts - c) @ n
        keep = np.abs(dist) < 0.03
        if keep.sum() < 100:
            return None
    height = float(-(c @ n))  # camera origin's distance to the plane
    pitch = math.degrees(math.asin(np.clip(-n[2], -1, 1)))  # optical axis below the horizon
    roll = math.degrees(math.atan2(n[0], -n[1]))
    return pitch, roll, height


def selftest():
    """Synthetic floor seen by a D435-like camera (848 x 480, fx 425) at the training pose; the resampled image must
    match the analytic floor in the simulated pinhole wherever the real camera sees it."""
    fx = fy = 425.0
    w, h, cx, cy = 848, 480, 423.5, 239.5
    tilt, hc = math.radians(15.0), 0.43
    vs, us = np.mgrid[0:h, 0:w].astype(np.float64)
    y = (vs - cy) / fy
    denom = math.sin(tilt) + y * math.cos(tilt)
    src = np.where(denom > 1e-6, hc / np.maximum(denom, 1e-6), 0.0)  # z-depth of the floor, 0 above the horizon
    src[src > 12.0] = 0.0
    rs = Resampler(fx, fy, cx, cy, w, h, window=5, outside="far")
    out = rs(src.astype(np.float32))
    xs, ys = target_rays()
    dn = math.sin(tilt) + ys * math.cos(tilt)
    ref = np.where(dn > 1e-6, hc / np.maximum(dn, 1e-6), 0.0)
    ref[ref > 12.0] = 0.0
    m = rs.inside & (ref > 0) & (ref < 8)
    rel = np.abs(out[m] - ref[m]) / ref[m]
    print("coverage of the target view: %.1f%% (rows %d-%d fully inside)" % (
        100 * rs.coverage, np.where(rs.inside.all(1))[0].min(), np.where(rs.inside.all(1))[0].max()))
    print("floor depth error inside the view: median %.2f%%, max %.2f%%" % (100 * np.median(rel), 100 * rel.max()))
    est = fit_floor(src.astype(np.float32), fx, fy, cx, cy)
    print("floor fit: pitch %.2f deg (true 15), roll %.2f, height %.3f m (true 0.43)" % est)
    band = out.copy()
    band[:, :5] = 0.0  # D435-style left no-reading band
    band[30, 40:60] = 0.0  # a long run stays missing
    filled = fill_holes(band)
    band_ok = np.allclose(filled[:, :5], band[:, 5:6]) and (filled[30, 40:60] == 0).all()
    print("hole fill: left band filled from its neighbour, 20-px run kept:", band_ok)
    enc = normalize(out)
    print("encoded range %.3f .. %.3f (10 m = -0.475, 0.25 m = 0.5)" % (enc.min(), enc.max()))
    ok = np.median(rel) < 0.01 and abs(est[0] - 15) < 0.5 and abs(est[2] - 0.43) < 0.01 and band_ok
    print("SELFTEST", "PASSED" if ok else "FAILED")
    return 0 if ok else 1


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--depth_topic", default="/d435i/depth/image_rect_raw")
    p.add_argument("--info_topic", default="/d435i/depth/camera_info")
    p.add_argument("--port", type=int, default=5570)
    p.add_argument("--window", type=int, default=0,
                   help="median window in source pixels (1 = nearest, as in sim; 0 = auto: the odd size closest to one "
                        "target pixel's footprint, e.g. 3 at 240x136, 9 at 848x480)")
    p.add_argument("--outside", choices=["edge", "far"], default="edge",
                   help="target pixels outside the real field of view: copy the nearest edge pixel, or read 10 m")
    p.add_argument("--rotate180", action="store_true", help="camera mounted upside down")
    p.add_argument("--fill_run", type=int, default=8,
                   help="fill missing runs up to this many target pixels along a row (0 = off)")
    p.add_argument("--report_mount", action="store_true",
                   help="print camera pitch/roll/height from the floor every 2 s (stand on flat open floor)")
    p.add_argument("--dump", default="", help="save the next 30 encoded frames to this .npy file and keep running")
    p.add_argument("--selftest", action="store_true")
    a = p.parse_args()
    if a.selftest:
        return selftest()

    import rclpy
    from rclpy.node import Node
    from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import CameraInfo, Image

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    dest = ("127.0.0.1", a.port)

    class Sender(Node):
        def __init__(self):
            super().__init__("depth_student_sender")
            qos = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST, reliability=ReliabilityPolicy.BEST_EFFORT)
            self.rs = None
            self.K = None
            self.seq = 0
            self.dump = []
            self.t_stats = time.monotonic()
            self.n_stats = 0
            self.lat_stats = []
            self.proc_stats = []
            self.t_mount = 0.0
            self.create_subscription(CameraInfo, a.info_topic, self.on_info, qos)
            self.create_subscription(Image, a.depth_topic, self.on_depth, qos)
            self.get_logger().info("waiting for %s and %s" % (a.info_topic, a.depth_topic))

        def on_info(self, msg):
            if self.rs is not None:
                return
            fx, fy, cx, cy = msg.k[0], msg.k[4], msg.k[2], msg.k[5]
            self.K = (fx, fy, cx, cy)
            window = a.window if a.window > 0 else max(1, 2 * int(round(fx / TARGET_F / 2.0 - 0.5)) + 1)
            self.rs = Resampler(fx, fy, cx, cy, msg.width, msg.height, window, a.outside, a.rotate180)
            hfov = 2 * math.degrees(math.atan(msg.width / (2 * fx)))
            vfov = 2 * math.degrees(math.atan(msg.height / (2 * fy)))
            self.get_logger().info(
                "camera %dx%d fx %.1f fy %.1f (%.1f x %.1f deg); target 87 x 64.6 deg; %.1f%% of target pixels "
                "inside the camera view, the rest: %s; median window %d" % (msg.width, msg.height, fx, fy, hfov, vfov,
                                                                            100 * self.rs.coverage, a.outside, window))

        def on_depth(self, msg):
            if self.rs is None:
                return
            t0 = time.monotonic_ns()
            stamp_ns = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
            latency_ns = time.time_ns() - stamp_ns  # capture (ROS time) -> now
            if not 0 <= latency_ns < 2_000_000_000:  # clock mismatch: assume capture = arrival
                latency_ns = 0
            capture_mono = t0 - latency_ns
            depth = image_to_metres(msg)
            if depth.shape != (self.rs.height, self.rs.width):
                self.get_logger().error("depth %s does not match camera_info" % (depth.shape,))
                return
            frame = normalize(fill_holes(self.rs(depth), a.fill_run))
            sock.sendto(HEADER.pack(b"QDEP", 1, self.seq & 0xFFFFFFFF, TARGET_H, TARGET_W, capture_mono)
                        + frame.tobytes(), dest)
            self.seq += 1
            t1 = time.monotonic_ns()
            self.n_stats += 1
            self.lat_stats.append((t1 - capture_mono) * 1e-6)
            self.proc_stats.append((t1 - t0) * 1e-6)
            if a.dump and len(self.dump) < 30:
                self.dump.append(frame)
                if len(self.dump) == 30:
                    np.save(a.dump, np.stack(self.dump))
                    self.get_logger().info("saved 30 frames to %s" % a.dump)
            now = time.monotonic()
            if now - self.t_stats >= 5.0:
                self.get_logger().info("%.1f Hz, capture->sent %.0f ms (max %.0f), processing %.1f ms" % (
                    self.n_stats / (now - self.t_stats), np.mean(self.lat_stats), np.max(self.lat_stats),
                    np.mean(self.proc_stats)))
                self.t_stats, self.n_stats, self.lat_stats, self.proc_stats = now, 0, [], []
            if a.report_mount and now - self.t_mount >= 2.0:
                self.t_mount = now
                est = fit_floor(depth, *self.K)
                if est is None:
                    self.get_logger().info("mount: no floor found in the lower half of the image")
                else:
                    self.get_logger().info("mount: pitch %.1f deg down (trained 10-20), roll %.1f deg, height "
                                           "%.3f m above the floor (trained ~0.43 standing)" % est)

    rclpy.init()
    node = Sender()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
