#!/usr/bin/env python2
# -*- coding: utf-8 -*-
"""Loop closure + pose-graph backend for the FAST-LIO2 web exporter.

FAST-LIO2 is a LiDAR-inertial *odometry* front end: it has no place
recognition, no loop detection and no global optimisation.  Over a loop the
map therefore stays split where the estimate drifted.  This module adds the
missing back end without touching FAST-LIO2:

  * keyframes are built from the registered scans that FAST-LIO2 already
    publishes (each one is transformed back into the sensor body frame);
  * revisited keyframes are detected by spatial proximity and verified with
    point-to-point ICP (scipy cKDTree, vendored under vendor/py2);
  * a small SE(3) pose graph (odometry edges + verified loop edges) is
    optimised with scipy.optimize.least_squares;
  * the exporter rebuilds its global map from the corrected keyframe poses.

It is deliberately dependency-light (numpy + scipy only) so it runs next to
FAST-LIO2 on the same machine, including the Jetson Nano.
"""

import math
import os
import sys

import numpy as np

# The built-in odometry uses the vendored scipy wheel; do the same when this
# module is imported outside scripts/start_slam.sh (e.g. by roslaunch directly).
_HERE = os.path.dirname(os.path.abspath(__file__))
_ROOT = os.path.abspath(os.path.join(_HERE, "..", "..", "..", ".."))
_VENDOR = os.path.join(_ROOT, "vendor", "py2")
if _VENDOR not in sys.path:
    sys.path.insert(0, _VENDOR)

from scipy.spatial import cKDTree  # noqa: E402
from scipy.sparse import lil_matrix  # noqa: E402
from scipy.sparse.linalg import spsolve  # noqa: E402
from scipy.spatial.transform import Rotation  # noqa: E402


# ------------------------------- SO(3)/SE(3) --------------------------------
def so3_exp(rotvec):
    return Rotation.from_rotvec(np.asarray(rotvec, dtype=float)).as_dcm()


def so3_log(matrix):
    return Rotation.from_dcm(np.asarray(matrix, dtype=float)).as_rotvec()


def se3_exp(xi):
    """Retraction on SE(3): translation + axis-angle rotation."""
    xi = np.asarray(xi, dtype=float)
    T = np.eye(4)
    T[:3, :3] = so3_exp(xi[3:6])
    T[:3, 3] = xi[0:3]
    return T


def se3_log(T):
    """Inverse of se3_exp (translation is not V-coupled; consistent retraction)."""
    T = np.asarray(T, dtype=float)
    return np.concatenate((T[:3, 3], so3_log(T[:3, :3])))


def inv(T):
    """Fast inverse of a rigid 4x4 transform."""
    T = np.asarray(T, dtype=float)
    R = T[:3, :3]
    out = np.eye(4)
    out[:3, :3] = R.T
    out[:3, 3] = -R.T.dot(T[:3, 3])
    return out


def transform_from_pose(position, orientation):
    """Build a 4x4 pose from nav_msgs position + quaternion (x,y,z,w)."""
    T = np.eye(4)
    T[:3, :3] = Rotation.from_quat(
        [orientation.x, orientation.y, orientation.z, orientation.w]).as_dcm()
    T[:3, 3] = [position.x, position.y, position.z]
    return T


def pose_from_matrix(T):
    T = np.asarray(T, dtype=float)
    q = Rotation.from_dcm(T[:3, :3]).as_quat()
    return (T[0, 3], T[1, 3], T[2, 3], q[0], q[1], q[2], q[3])


def rotation_angle(R):
    value = (np.trace(R) - 1.0) * 0.5
    value = min(1.0, max(-1.0, value))
    return math.acos(value)


# ------------------------------- point cloud --------------------------------
def voxel_downsample(points, voxel):
    """Downsample an Nx3 float array; returns a contiguous Nx3 array."""
    if points is None or len(points) == 0:
        return np.zeros((0, 3), dtype=float)
    step = float(voxel)
    if step <= 0.0:
        return np.asarray(points, dtype=float)
    keys = np.floor(np.asarray(points, dtype=float) / step).astype(np.int64)
    # np.unique gives one representative per voxel without a Python dict.
    _, index = np.unique(keys, axis=0, return_index=True)
    return np.asarray(points, dtype=float)[index]


def _rigid_from_correspondences(src, dst):
    """Least-squares rigid transform mapping src -> dst (Kabsch/Umeyama)."""
    if len(src) < 3:
        return None
    cs = src.mean(axis=0)
    cd = dst.mean(axis=0)
    H = (src - cs).T.dot(dst - cd)
    try:
        U, _S, Vt = np.linalg.svd(H)
    except np.linalg.LinAlgError:
        return None
    R = Vt.T.dot(U.T)
    if np.linalg.det(R) < 0:
        Vt[-1, :] *= -1
        R = Vt.T.dot(U.T)
    t = cd - R.dot(cs)
    return R, t


def icp_align(source, target, init, max_iter=20, max_corr=1.0,
              min_inliers=30):
    """Point-to-point ICP aligning ``source`` (current) onto ``target`` (old).

    ``init`` is the initial 4x4 transform mapping source points to target
    points.  Returns ``(T, fitness, inlier_ratio)`` or ``None``.
    """
    source = np.asarray(source, dtype=float)
    target = np.asarray(target, dtype=float)
    if len(source) < min_inliers or len(target) < min_inliers:
        return None
    tree = cKDTree(target)
    T = np.asarray(init, dtype=float).copy()
    for _ in range(max_iter):
        R = T[:3, :3]
        t = T[:3, 3]
        moved = source.dot(R.T) + t
        distances, indices = tree.query(moved, k=1)
        mask = distances < max_corr
        count = int(mask.sum())
        if count < min_inliers:
            return None
        fit = _rigid_from_correspondences(source[mask], target[indices[mask]])
        if fit is None:
            return None
        new_R, new_t = fit
        step = np.eye(4)
        step[:3, :3] = new_R
        step[:3, 3] = new_t
        delta = inv(T).dot(step)
        T = step
        if np.linalg.norm(delta[:3, 3]) < 1e-4 and \
                rotation_angle(delta[:3, :3]) < 1e-4:
            break
    moved = source.dot(T[:3, :3].T) + T[:3, 3]
    distances, _ = tree.query(moved, k=1)
    mask = distances < max_corr
    count = int(mask.sum())
    if count == 0:
        return None
    fitness = float(distances[mask].mean())
    ratio = float(count) / float(len(source))
    return T, fitness, ratio


# ------------------------------- pose graph ---------------------------------
class PoseGraph(object):
    """Small SE(3) pose graph with odometry and loop edges.

    Optimised with a hand-written Levenberg-Marquardt Gauss-Newton.  A solver
    library (g2o/GTSAM) would be nicer, but neither is installed here; the
    graph is small (one node per keyframe), so dense/sparse normal equations
    are enough and avoid scipy's very slow global numerical Jacobian.
    """

    def __init__(self, trans_sigma=0.10, rot_sigma=0.03):
        self.trans_sigma = float(trans_sigma)
        self.rot_sigma = float(rot_sigma)
        self.poses = []          # current estimate, 4x4
        self.edges = []          # (i, j, Z_ij, weight)
        self.fixed_pose = None   # gauge: first pose stays where it started

    def add_pose(self, T):
        T = np.asarray(T, dtype=float).copy()
        if not self.poses:
            self.fixed_pose = T.copy()
        self.poses.append(T)
        return len(self.poses) - 1

    def add_edge(self, i, j, Z, weight=1.0):
        self.edges.append((int(i), int(j), np.asarray(Z, dtype=float), float(weight)))

    @staticmethod
    def _edge_error(Ti, Tj, Z):
        E = inv(Z).dot(inv(Ti)).dot(Tj)
        return se3_log(E)

    def _scale(self, weight):
        return (math.sqrt(max(weight, 0.0)) *
                np.array([1.0 / self.trans_sigma] * 3 +
                         [1.0 / self.rot_sigma] * 3))

    def _cost(self):
        total = 0.0
        for i, j, Z, weight in self.edges:
            r = self._edge_error(self.poses[i], self.poses[j], Z) * \
                self._scale(weight)
            total += float(r.dot(r))
        if self.fixed_pose is not None:
            r = se3_log(inv(self.fixed_pose).dot(self.poses[0])) * 100.0
            total += float(r.dot(r))
        return total

    def _edge_jacobian(self, i, j, Z, weight, steps=None, eps=1e-5):
        Ti = self.poses[i]
        Tj = self.poses[j]
        scale = self._scale(weight)
        Ji = np.zeros((6, 6))
        Jj = np.zeros((6, 6))
        if steps is None:
            steps = [(se3_exp(np.eye(6)[k] * eps),
                      se3_exp(np.eye(6)[k] * -eps)) for k in range(6)]
        for k in range(6):
            step, back = steps[k]
            rp = self._edge_error(Ti.dot(step), Tj, Z)
            rm = self._edge_error(Ti.dot(back), Tj, Z)
            Ji[:, k] = ((rp - rm) / (2.0 * eps)) * scale
            rp = self._edge_error(Ti, Tj.dot(step), Z)
            rm = self._edge_error(Ti, Tj.dot(back), Z)
            Jj[:, k] = ((rp - rm) / (2.0 * eps)) * scale
        r = self._edge_error(Ti, Tj, Z) * scale
        return r, Ji, Jj

    def optimize(self, rounds=3, max_nfev=None):
        """Run Levenberg-Marquardt; returns True when it converged/applied."""
        del max_nfev  # kept for API compatibility with the old signature
        if len(self.poses) < 2:
            return False
        lam = 1e-4
        eps = 1e-5
        steps = [(se3_exp(np.eye(6)[k] * eps),
                  se3_exp(np.eye(6)[k] * -eps)) for k in range(6)]
        for _round in range(rounds):
            n = 6 * len(self.poses)
            dense = n <= 1200
            H = np.zeros((n, n)) if dense else lil_matrix((n, n))
            b = np.zeros(n)
            for i, j, Z, weight in self.edges:
                r, Ji, Jj = self._edge_jacobian(
                    i, j, Z, weight, steps=steps, eps=eps)
                ii = slice(i * 6, i * 6 + 6)
                jj = slice(j * 6, j * 6 + 6)
                H[ii, ii] += Ji.T.dot(Ji)
                H[ii, jj] += Ji.T.dot(Jj)
                H[jj, ii] += Jj.T.dot(Ji)
                H[jj, jj] += Jj.T.dot(Jj)
                b[ii] += Ji.T.dot(r)
                b[jj] += Jj.T.dot(r)
            if self.fixed_pose is not None:
                T0 = self.poses[0]
                r0 = se3_log(inv(self.fixed_pose).dot(T0)) * 100.0
                J0 = np.zeros((6, 6))
                for k in range(6):
                    step, back = steps[k]
                    rp = se3_log(inv(self.fixed_pose).dot(
                        T0.dot(step))) * 100.0
                    rm = se3_log(inv(self.fixed_pose).dot(
                        T0.dot(back))) * 100.0
                    J0[:, k] = (rp - rm) / (2.0 * eps)
                H[0:6, 0:6] += J0.T.dot(J0)
                b[0:6] += J0.T.dot(r0)

            if dense:
                for d in range(n):
                    H[d, d] += lam
                try:
                    dx = np.linalg.solve(H, -b)
                except np.linalg.LinAlgError:
                    return False
            else:
                for d in range(n):
                    H[d, d] += lam
                try:
                    dx = spsolve(H.tocsc(), -b)
                except Exception:  # noqa: BLE001 - singular/degenerate graph
                    return False
            if not np.all(np.isfinite(dx)):
                return False
            if np.linalg.norm(dx) < 1e-8:
                break

            old_cost = self._cost()
            old_poses = [T.copy() for T in self.poses]
            accepted = False
            step = 1.0
            for _try in range(6):
                for i in range(len(self.poses)):
                    self.poses[i] = old_poses[i].dot(
                        se3_exp(step * dx[i * 6:(i + 1) * 6]))
                new_cost = self._cost()
                if new_cost < old_cost:
                    lam = max(lam * 0.5, 1e-9)
                    accepted = True
                    break
                lam *= 10.0
                step *= 0.5
            if not accepted:
                self.poses = old_poses
                break
        return True


# ------------------------------- loop closure -------------------------------
class LoopClosure(object):
    """Keyframe store, ICP loop detection and pose-graph optimisation."""

    def __init__(self, keyframe_distance=0.8, keyframe_angle=0.35,
                 search_radius=4.0, min_gap=8, voxel=0.25,
                 icp_max_corr=0.9, max_keyframes=1200):
        self.keyframe_distance = float(keyframe_distance)
        self.keyframe_angle = float(keyframe_angle)
        self.search_radius = float(search_radius)
        self.min_gap = int(min_gap)
        self.voxel = float(voxel)
        self.icp_max_corr = float(icp_max_corr)
        self.max_keyframes = int(max_keyframes)

        self.graph = PoseGraph()
        self.keyframes = []      # dicts: raw, pose, cloud, stamp
        self.loop_pairs = set()
        self.latest_raw = None
        self.latest_stamp = 0.0
        self.generation = 0
        self.loop_count = 0
        self.last_loop = None

    # -- helpers ---------------------------------------------------------
    def _corrected_for_raw(self, raw):
        if not self.keyframes:
            return np.asarray(raw, dtype=float).copy()
        last = self.keyframes[-1]
        return last["pose"].dot(inv(last["raw"])).dot(raw)

    def update_odometry(self, raw, stamp):
        self.latest_raw = np.asarray(raw, dtype=float)
        self.latest_stamp = float(stamp)
        return self._corrected_for_raw(self.latest_raw)

    def corrected_current_pose(self):
        if self.latest_raw is None:
            return np.eye(4)
        return self._corrected_for_raw(self.latest_raw)

    def world_to_local(self, points_world, pose):
        return (np.asarray(points_world, dtype=float) - pose[:3, 3]).dot(
            pose[:3, :3])

    # -- keyframe ingestion ----------------------------------------------
    def add_frame(self, points_local, stamp):
        """Offer a body-frame scan; returns True when the graph was corrected."""
        if self.latest_raw is None or len(points_local) == 0:
            return False
        if self.keyframes:
            last = self.keyframes[-1]
            delta = inv(last["pose"]).dot(self.corrected_current_pose())
            distance = float(np.linalg.norm(delta[:3, 3]))
            angle = rotation_angle(delta[:3, :3])
            if distance < self.keyframe_distance and \
                    angle < self.keyframe_angle:
                return False
        else:
            distance = float("inf")
            angle = float("inf")

        points = voxel_downsample(points_local, self.voxel)
        if len(points) < 50:
            return False

        pose = self.corrected_current_pose()
        raw = self.latest_raw.copy()
        kf = {
            "raw": raw,
            "pose": pose,
            "cloud": points,
            "stamp": float(stamp),
        }
        self.keyframes.append(kf)
        index = self.graph.add_pose(pose)

        if index > 0:
            previous = self.keyframes[index - 1]
            Z = inv(previous["raw"]).dot(raw)
            self.graph.add_edge(index - 1, index, Z, weight=1.0)

        # Keep memory bounded; drop the oldest keyframes from the live graph.
        if len(self.keyframes) > self.max_keyframes:
            self.keyframes.pop(0)
            self.graph.poses.pop(0)
            self.graph.edges = [
                (i - 1, j - 1, Z, w) for (i, j, Z, w) in self.graph.edges
                if i > 0 and j > 0
            ]
            self.loop_pairs = set(
                (i - 1, j - 1) for (i, j) in self.loop_pairs
                if i > 0 and j > 0)
            if self.graph.poses:
                self.graph.fixed_pose = self.graph.poses[0].copy()
            index -= 1

        corrected = self._detect_and_close(index)
        return corrected

    def _candidate_indices(self, index):
        current = self.keyframes[index]["pose"]
        candidates = []
        for k in range(0, index - self.min_gap):
            other = self.keyframes[k]["pose"]
            distance = float(np.linalg.norm(current[:3, 3] - other[:3, 3]))
            if distance <= self.search_radius:
                candidates.append((distance, k))
        candidates.sort(key=lambda item: item[0])
        return [k for _distance, k in candidates[:3]]

    def _detect_and_close(self, index):
        current = self.keyframes[index]
        accepted = False
        for k in self._candidate_indices(index):
            pair = (k, index)
            if pair in self.loop_pairs:
                continue
            target = self.keyframes[k]
            init = inv(target["pose"]).dot(current["pose"])
            result = icp_align(
                current["cloud"], target["cloud"], init,
                max_corr=self.icp_max_corr)
            if result is None:
                continue
            Z, fitness, ratio = result
            if ratio < 0.55 or fitness > 0.30:
                continue
            # Reject an ICP result that moved implausibly far from odometry.
            delta = inv(init).dot(Z)
            if np.linalg.norm(delta[:3, 3]) > 1.2 or \
                    rotation_angle(delta[:3, :3]) > 0.45:
                continue
            self.graph.add_edge(k, index, Z, weight=0.7)
            self.loop_pairs.add(pair)
            self.loop_count += 1
            self.last_loop = (k, index, fitness, ratio)
            accepted = True

        if not accepted:
            return False
        if not self.graph.optimize():
            return False
        # Refresh the keyframe estimates from the optimised graph.
        for i, kf in enumerate(self.keyframes):
            if i < len(self.graph.poses):
                kf["pose"] = self.graph.poses[i]
        self.generation += 1
        return True

    # -- corrected output ------------------------------------------------
    def build_map(self):
        chunks = []
        for kf in self.keyframes:
            cloud = kf["cloud"]
            pose = kf["pose"]
            chunks.append(cloud.dot(pose[:3, :3].T) + pose[:3, 3])
        if not chunks:
            return np.zeros((0, 3), dtype=float)
        world = np.vstack(chunks)
        # Keyframe clouds already carry local voxel filtering; a light global
        # pass keeps the replay into the web map bounded.
        return voxel_downsample(world, max(self.voxel * 0.75, 0.05))

    def corrected_trajectory(self):
        return [tuple(float(v) for v in kf["pose"][:3, 3])
                for kf in self.keyframes]

    def stats(self):
        return {
            "keyframes": len(self.keyframes),
            "loops": self.loop_count,
            "generation": self.generation,
            "last_loop": self.last_loop,
        }
