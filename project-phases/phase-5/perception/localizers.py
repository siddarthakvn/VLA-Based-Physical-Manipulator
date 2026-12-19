"""Phase 4 socket localizers M1 (ArUco marker) and M2 (markerless classical). See ADR 0004.

Each returns a dict: valid, T_cam_port (4x4, metres, camera optical frame), quality (reprojection
RMS in px), method, and notes. They never command motion.
"""

import cv2
import numpy as np
from scipy.optimize import least_squares

from common import RESOLUTION, inv, project, se3


class MarkerLocalizer:
    """M1: detect the plate's ArUco marker, IPPE planar pose, then the fixed marker -> port offset.
    Of IPPE's two solutions, keep the one closer in rotation to the prior (the nominal fixture)."""

    name = "M1_marker"

    def __init__(self, calib, fixture, refine_edges=True):
        self.c, self.f, self.refine_edges = calib, fixture, refine_edges
        self.name = "M1_marker" + ("" if refine_edges else "_subpix_only")
        params = cv2.aruco.DetectorParameters()
        params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        self.det = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, fixture.marker_dict)),
                                           params)
        s = fixture.marker_size / 2
        self.obj = np.array([[-s, s, 0], [s, s, 0], [s, -s, 0], [-s, -s, 0]], np.float32)
        self.T_marker_port = np.linalg.inv(fixture.T_port_marker)

    @staticmethod
    def edge_refine(gray, uv, half=4.0, step=0.1, gamma=2.2):
        """Corners of a blurred dark square sit inside the true ones (detected ~0.4-1.1 px short on
        a 56 px marker), but a straight edge's 50 % crossing is unbiased under symmetric blur. Fit
        each border edge at that crossing along outward normals, then intersect adjacent edges.
        Blur mixes linear light, so the crossing is taken after undoing the sRGB-like gamma."""
        g = 255.0 * (gray.astype(np.float32) / 255.0) ** gamma
        cen = uv.mean(0)
        offs = np.arange(-half, half + step / 2, step)
        lines = []
        for i in range(4):
            a, b = uv[i], uv[(i + 1) % 4]
            d = (b - a) / np.linalg.norm(b - a)
            n = np.array([d[1], -d[0]])
            if np.dot(n, (a + b) / 2 - cen) < 0:
                n = -n
            pts = []
            for t in np.linspace(0.2, 0.8, 13):
                p = a + t * (b - a)
                xy = (p[None] + offs[:, None] * n[None]).astype(np.float32)
                prof = cv2.remap(g, xy[:, 0].reshape(1, -1), xy[:, 1].reshape(1, -1), cv2.INTER_LINEAR).ravel()
                lo, hi = np.median(prof[:15]), np.median(prof[-15:])
                if hi - lo < 20:
                    continue
                k = np.nonzero(prof >= (lo + hi) / 2)[0]
                k = k[k > 0]
                if not len(k):
                    continue
                j = k[0]
                s = offs[j - 1] + step * ((lo + hi) / 2 - prof[j - 1]) / max(prof[j] - prof[j - 1], 1e-6)
                pts.append(p + s * n)
            if len(pts) < 5:
                return uv
            pts = np.array(pts)
            c0 = pts.mean(0)
            _, _, vt = np.linalg.svd(pts - c0)
            lines.append((c0, vt[0]))
        out = []
        for i in range(4):
            (p1, d1), (p2, d2) = lines[i - 1], lines[i]
            st = np.linalg.solve(np.column_stack([d1, -d2]), p2 - p1)
            out.append(p1 + st[0] * d1)
        out = np.array(out, np.float32)
        return out if np.max(np.linalg.norm(out - uv, axis=1)) < 3.0 else uv

    def __call__(self, img, prior_T_cam_port):
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        corners, ids, _ = self.det.detectMarkers(gray)
        if ids is None or self.f.marker_id not in ids.ravel():
            return {"valid": False, "method": self.name}
        uv = corners[list(ids.ravel()).index(self.f.marker_id)].reshape(4, 2).astype(np.float32)
        if self.refine_edges:
            uv = self.edge_refine(gray, uv)
        n, rvecs, tvecs, errs = cv2.solvePnPGeneric(self.obj, uv, self.c.K, self.c.dist, flags=cv2.SOLVEPNP_IPPE_SQUARE)
        prior_R = (prior_T_cam_port @ self.f.T_port_marker)[:3, :3]
        best = min(range(n), key=lambda i: np.linalg.norm(cv2.Rodrigues(rvecs[i])[0] - prior_R))
        T_cam_marker = se3(cv2.Rodrigues(rvecs[best])[0], tvecs[best])
        return {"valid": True, "method": self.name, "T_cam_port": T_cam_marker @ self.T_marker_port,
                "quality": float(errs[best]), "marker_px": float(np.linalg.norm(uv[0] - uv[1]))}


class OpeningLocalizer:
    """M2: markerless, model-based edge fit. The opening outline (cited 11.91 x 6.83 mm) is projected
    for candidate positions around the prior, with the rotation taken from the prior, and scored by
    the image gradient across each projected edge. A coarse-to-fine grid search keeps it global
    within the prior's uncertainty. Edge samples inside the gripper mask are ignored (the plug
    often hides the lower edge). A dark-blob threshold was tried first and failed: it finds only
    the shadowed back of the opening, not its rim.

    valid when the best score exceeds `threshold`, set from the TRAIN split's no-jack frames."""

    name = "M2_opening"
    # Search boxes in the prior port frame (up, lateral, depth): the first covers the fixture
    # placement uncertainty (+-10 mm up/lateral, +-5 mm depth) plus the mount residual.
    SEARCH = [((11e-3, 11e-3, 6.5e-3), (1e-3, 1e-3, 1e-3)),
              ((1.5e-3, 1.5e-3, 3e-3), (0.25e-3, 0.25e-3, 0.5e-3)),
              ((0.3e-3, 0.3e-3, 0.6e-3), (0.05e-3, 0.05e-3, 0.1e-3))]
    SAMPLES_PER_EDGE = 12

    def __init__(self, calib, fixture, gripper_mask=None, threshold=None, name=None):
        self.c, self.f, self.threshold = calib, fixture, threshold
        self.name = name or self.name
        self.mask = None
        if gripper_mask is not None:
            self.mask = cv2.dilate((gripper_mask > 0).astype(np.uint8), np.ones((5, 5), np.uint8))
        o = fixture.opening
        self.obj4 = np.array([o["port_tl"], o["port_tr"], o["port_br"], o["port_bl"]], float)
        s = np.linspace(0.1, 0.9, self.SAMPLES_PER_EDGE)
        self.samples = np.concatenate([self.obj4[i] + s[:, None] * (self.obj4[(i + 1) % 4] - self.obj4[i])
                                       for i in range(4)])
        self.edge_of = np.repeat(np.arange(4), self.SAMPLES_PER_EDGE)

    def _gradients(self, img):
        g = (cv2.cvtColor(img, cv2.COLOR_BGR2GRAY).astype(np.float32) / 255.0) ** 2.2
        g = cv2.GaussianBlur(g, (0, 0), 1.0)
        return cv2.Sobel(g, cv2.CV_32F, 1, 0, ksize=3), cv2.Sobel(g, cv2.CV_32F, 0, 1, ksize=3)

    def _score(self, gx, gy, R, ts, normals):
        P = (R @ self.samples.T)[None] + ts[:, :, None]  # (M, 3, S)
        uv = np.einsum("ij,mjs->mis", self.c.K, P)
        u, v = uv[:, 0] / uv[:, 2], uv[:, 1] / uv[:, 2]  # (M, S)
        mu, mv = u.astype(np.float32), v.astype(np.float32)
        sx = cv2.remap(gx, mu, mv, cv2.INTER_LINEAR, borderValue=0)
        sy = cv2.remap(gy, mu, mv, cv2.INTER_LINEAR, borderValue=0)
        val = np.abs(sx * normals[None, :, 0] + sy * normals[None, :, 1])
        ok = (u >= 1) & (u < RESOLUTION[0] - 1) & (v >= 1) & (v < RESOLUTION[1] - 1)
        if self.mask is not None:
            ui, vi = np.clip(u.astype(int), 0, RESOLUTION[0] - 1), np.clip(v.astype(int), 0, RESOLUTION[1] - 1)
            ok &= self.mask[vi, ui] == 0
        return (val * ok).sum(1) / np.maximum(ok.sum(1), 1), ok

    def __call__(self, img, prior):
        gx, gy = self._gradients(img)
        R, t = prior[:3, :3], prior[:3, 3].copy()
        c4 = project(self.c.K, prior, self.obj4)
        normals = []
        for i in range(4):
            d = c4[(i + 1) % 4] - c4[i]
            normals.append(np.array([d[1], -d[0]]) / np.linalg.norm(d))
        normals = np.repeat(np.array(normals), self.SAMPLES_PER_EDGE, axis=0)
        for half, step in self.SEARCH:
            axes = [np.arange(-h, h + s / 2, s) for h, s in zip(half, step)]
            ts = t + np.stack(np.meshgrid(*axes, indexing="ij"), -1).reshape(-1, 3) @ R.T
            sc, ok = self._score(gx, gy, R, ts, normals)
            best = int(np.argmax(sc))
            t = ts[best]
        frac_visible = float(ok[best].mean())
        edges_visible = int(sum(ok[best][self.edge_of == e].mean() > 0.5 for e in range(4)))
        out = {"method": self.name, "T_cam_port": se3(R, t), "quality": float(sc[best]),
               "edges_visible": edges_visible, "sample_fraction_visible": frac_visible}
        out["valid"] = bool(edges_visible >= 3 and (self.threshold is None or sc[best] > self.threshold))
        return out


class PlugEdgeLocalizer:
    """P1a: held plug, classical. Model-based edge tracking (RAPiD-style) of the plug body's top
    face (11.68 x 22.48 mm, cited dimensions) from the nominal grasp: project sample points on the
    4 edges, search along each edge normal for the strongest gradient, then solve a robust 6-DoF
    pose update; repeat with a shrinking search window.

    The update is a MAP estimate: edge residuals (assumed 0.5 px noise) plus a weak Gaussian prior
    on the grasp about the nominal (plug_tip axes). Without the prior the out-of-plane tilt of the
    foreshortened face was unconstrained and the solve diverged on validation (22 deg p95).
    GRASP_SIGMA is an ASSUMPTION (jaw tolerance), not a measured value."""

    name = "P1a_plug_edges"
    EDGE_SIGMA_PX = 0.5
    GRASP_SIGMA = (1.0e-3, 0.5e-3, 2.0e-3, np.radians(3.0), np.radians(3.0), np.radians(5.0))  # x y z, rx ry rz
    WINDOWS_PX = (10, 7, 5, 4, 3, 3, 2, 2)
    SAMPLES_PER_EDGE = 14

    def __init__(self, calib, plug):
        self.c, self.p = calib, plug
        c4 = np.array([plug.top_face[k] for k in ("nose_l", "nose_r", "back_r", "back_l")])
        s = np.linspace(0.1, 0.9, self.SAMPLES_PER_EDGE)
        self.samples = np.concatenate([c4[i] + s[:, None] * (c4[(i + 1) % 4] - c4[i]) for i in range(4)])
        self.dirs = np.repeat(np.array([c4[(i + 1) % 4] - c4[i] for i in range(4)]), self.SAMPLES_PER_EDGE, axis=0)

    def __call__(self, img, prior):
        g = (cv2.cvtColor(img, cv2.COLOR_BGR2GRAY).astype(np.float32) / 255.0) ** 2.2
        g = cv2.GaussianBlur(g, (0, 0), 1.0)
        gx, gy = cv2.Sobel(g, cv2.CV_32F, 1, 0, ksize=3), cv2.Sobel(g, cv2.CV_32F, 0, 1, ksize=3)
        T = prior.copy()
        for h in self.WINDOWS_PX:
            uv = project(self.c.K, T, self.samples)
            uv2 = project(self.c.K, T, self.samples + 1e-4 * self.dirs / np.linalg.norm(self.dirs, axis=1, keepdims=True))
            d = uv2 - uv
            n = np.c_[d[:, 1], -d[:, 0]] / np.linalg.norm(d, axis=1, keepdims=True)
            offs = np.arange(-h, h + 0.125, 0.25)
            pts = (uv[:, None, :] + offs[None, :, None] * n[:, None, :]).astype(np.float32)
            sx = cv2.remap(gx, pts[..., 0], pts[..., 1], cv2.INTER_LINEAR, borderValue=0)
            sy = cv2.remap(gy, pts[..., 0], pts[..., 1], cv2.INTER_LINEAR, borderValue=0)
            prof = np.abs(sx * n[:, None, 0] + sy * n[:, None, 1])
            k = prof.argmax(1)
            strength = prof[np.arange(len(k)), k]
            ok = strength > 0.2 * np.median(strength[strength > 0]) if (strength > 0).any() else strength > 0
            target = uv + offs[k][:, None] * n
            R0, t0 = T[:3, :3], T[:3, 3]

            def res(x, R0=R0, t0=t0, n=n, target=target, ok=ok):
                Tx = se3(cv2.Rodrigues(x[:3])[0] @ R0, t0 + x[3:])
                edge = np.sum((project(self.c.K, Tx, self.samples) - target) * n, 1)[ok] / self.EDGE_SIGMA_PX
                D = inv(prior) @ Tx
                dev = np.r_[D[:3, 3], cv2.Rodrigues(D[:3, :3])[0].ravel()] / np.array(self.GRASP_SIGMA)
                return np.r_[edge, dev]

            sol = least_squares(res, np.zeros(6), loss="soft_l1", f_scale=1.0, x_scale=[0.01] * 3 + [5e-4] * 3)
            T = se3(cv2.Rodrigues(sol.x[:3])[0] @ R0, t0 + sol.x[3:])
        e = sol.fun[:-6] * self.EDGE_SIGMA_PX
        inlier = float(np.mean(np.abs(e) < 1.5)) if len(e) else 0.0
        return {"valid": bool(ok.mean() > 0.5), "method": self.name, "T_cam_plug_tip": T,
                "quality": float(np.sqrt(np.mean(e ** 2))), "inlier_fraction": inlier}
