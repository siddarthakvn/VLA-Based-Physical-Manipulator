#!/usr/bin/env python3
"""Small keypoint network, trained from scratch (ADR 0004). Two targets share the code:
  M3   jack opening corners (port)
  P1b  held-plug top-face corners (plug)

  ~/isaacsim-511-env/bin/python perception/keypoint_net.py train [port|plug]   # train split; val for model selection

Port details:

Input: a 256 x 256 crop of the full-resolution image centred on the prior port projection, with
the ArUco marker painted out where M1 detects it (so the network cannot use the marker and stays a
markerless method). Output: the 4 opening corners (amodal: also when the plug hides them) via
spatial soft-argmax on stride-2 heatmaps, plus a jack-present logit. The pose is then solved
from the corners: position with the prior rotation (main) and full planar PnP (variant).

Plug: the crop is fixed at the nominal plug projection (the camera rides on link_5, so the plug
always sits near the same pixels); no presence head is used (the plug is in every image); the pose
is a full planar PnP on the 11.68 x 22.48 mm top face, choosing the IPPE solution nearest the
nominal grasp.
"""

import json
import sys
import time
from pathlib import Path

import cv2
import numpy as np
import torch
import torch.nn as nn
import torch.nn.functional as F
from scipy.optimize import least_squares

sys.path.insert(0, str(Path(__file__).resolve().parent))
from common import (CALIB, ROOT, Calibration, Fixture, Plug, inv, load_split, prior_cam_plug,  # noqa: E402
                    prior_cam_port, project, rot_deg, se3)
from localizers import MarkerLocalizer, PlugEdgeLocalizer  # noqa: E402

CROP = 256
CORNERS = ("port_tl", "port_tr", "port_br", "port_bl")
PLUG_CORNERS = ("nose_l", "nose_r", "back_r", "back_l")
MODELS = ROOT / "simulation/isaac/output/models"
MODEL_PATH = {"port": MODELS / "m3_keypoints.pt", "plug": MODELS / "p1_keypoints.pt"}
CACHE = {"port": str(MODELS / "m3_cache_{}.npz"), "plug": str(MODELS / "p1_cache_{}.npz")}
EPOCHS, BATCH, LR = 80, 32, 2e-3


def hide_marker(img, marker_loc):
    """Inpaint the marker quad found by the M1 detector (run-time information only)."""
    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    corners, ids, _ = marker_loc.det.detectMarkers(gray)
    if ids is None:
        return img
    mask = np.zeros(gray.shape, np.uint8)
    for c in corners:
        cv2.fillConvexPoly(mask, c.reshape(4, 2).astype(np.int32), 255)
    mask = cv2.dilate(mask, np.ones((7, 7), np.uint8))
    return cv2.inpaint(img, mask, 5, cv2.INPAINT_TELEA)


def crop_origin(uv_centre):
    x0 = int(round(uv_centre[0])) - CROP // 2
    y0 = int(round(uv_centre[1])) - CROP // 2
    return x0, y0


def take_crop(img, x0, y0):
    pad = CROP
    big = cv2.copyMakeBorder(img, pad, pad, pad, pad, cv2.BORDER_REPLICATE)
    return big[y0 + pad:y0 + pad + CROP, x0 + pad:x0 + pad + CROP]


def block(cin, cout, stride=1):
    return nn.Sequential(nn.Conv2d(cin, cout, 3, stride, 1, bias=False), nn.BatchNorm2d(cout), nn.ReLU(inplace=True),
                         nn.Conv2d(cout, cout, 3, 1, 1, bias=False), nn.BatchNorm2d(cout), nn.ReLU(inplace=True))


class KeypointNet(nn.Module):
    """U-Net-lite: 256 -> 16 encoder, decoder back to 128 (stride 2) heatmaps."""

    def __init__(self, k=4):
        super().__init__()
        self.e1, self.e2, self.e3, self.e4 = block(3, 32, 2), block(32, 64, 2), block(64, 128, 2), block(128, 256, 2)
        self.d3, self.d2, self.d1 = block(256 + 128, 128), block(128 + 64, 64), block(64 + 32, 32)
        self.head = nn.Conv2d(32, k, 1)
        self.present = nn.Linear(256, 1)
        ys, xs = torch.meshgrid(torch.arange(CROP // 2), torch.arange(CROP // 2), indexing="ij")
        self.register_buffer("grid", torch.stack([xs, ys], -1).float().reshape(-1, 2) * 2 + 0.5)

    def forward(self, x):
        e1 = self.e1(x)
        e2 = self.e2(e1)
        e3 = self.e3(e2)
        e4 = self.e4(e3)
        up = lambda a, b: torch.cat([F.interpolate(a, size=b.shape[-2:], mode="bilinear", align_corners=False), b], 1)
        d = self.d1(up(self.d2(up(self.d3(up(e4, e3)), e2)), e1))
        h = self.head(d).flatten(2)  # (B, K, 128*128)
        p = F.softmax(h, -1)
        uv = p @ self.grid  # (B, K, 2) in crop pixels (OpenCV centre convention)
        return uv, self.present(e4.mean((2, 3))).squeeze(1)


def build_cache(split, calib, fixture, marker_loc, target="port"):
    path = Path(CACHE[target].format(split))
    if path.exists():
        d = np.load(path)
        return d["x"], d["y"], d["pos"]
    true = json.loads(CALIB.read_text())["intrinsics_true_opencv"]
    K_true = np.array([[true["fx"], 0, true["cx"]], [0, true["fy"], true["cy"]], [0, 0, 1.0]])
    if target == "port":
        obj = np.array([fixture.opening[c] for c in CORNERS])
    else:
        plug = Plug()
        obj = np.array([plug.top_face[c] for c in PLUG_CORNERS])
        x0, y0 = crop_origin(project(calib.K, prior_cam_plug(calib, plug), [obj.mean(0)])[0])
    xs, ys, pos = [], [], []
    for r in load_split(split):
        img = cv2.imread(r["path"])
        if target == "port":
            img = hide_marker(img, marker_loc)
            x0, y0 = crop_origin(project(calib.K, prior_cam_port(r, calib, fixture), [(0, 0, 0)])[0])
        xs.append(take_crop(img, x0, y0))
        if target == "port" and r["negative"]:
            ys.append(np.zeros((4, 2)))
        elif target == "port":
            uv = project(K_true, r["T_camera_port"], obj)
            lab = np.array([r["keypoints"][c]["uv"] for c in CORNERS])
            assert np.abs(uv - lab).max() < 0.05, (r["image"], uv, lab)
            ys.append(uv - (x0, y0))
        else:
            ys.append(project(K_true, r["T_camera_plug_tip"], obj) - (x0, y0))
        pos.append(target == "plug" or not r["negative"])
    x, y, pos = np.array(xs), np.array(ys, np.float32), np.array(pos)
    path.parent.mkdir(parents=True, exist_ok=True)
    np.savez(path, x=x, y=y, pos=pos)
    return x, y, pos


def to_tensor(x, dev):
    return torch.from_numpy(x).to(dev).permute(0, 3, 1, 2).float() / 255.0


def augment(x):
    """Photometric only (geometry stays exact): gain, offset, gamma, colour cast, blur, noise."""
    b = x.shape[0]
    dev = x.device
    x = x ** torch.empty(b, 1, 1, 1, device=dev).uniform_(0.7, 1.4)
    x = x * torch.empty(b, 1, 1, 1, device=dev).uniform_(0.6, 1.3) * torch.empty(b, 3, 1, 1, device=dev).uniform_(0.9, 1.1)
    x = x + torch.empty(b, 1, 1, 1, device=dev).uniform_(-0.08, 0.08)
    if torch.rand(1).item() < 0.5:
        k = torch.tensor([1, 4, 6, 4, 1.0], device=dev)
        k = (k[:, None] * k[None]) / 256
        x = F.conv2d(F.pad(x, (2, 2, 2, 2), mode="replicate"), k.expand(3, 1, 5, 5), groups=3)
    x = x + torch.randn_like(x) * torch.empty(b, 1, 1, 1, device=dev).uniform_(0, 0.03)
    return x.clamp(0, 1)


def train(target="port"):
    torch.manual_seed(0)
    np.random.seed(0)
    dev = "cuda" if torch.cuda.is_available() else "cpu"
    calib, fixture = Calibration(), Fixture()
    ml = MarkerLocalizer(calib, fixture)
    xtr, ytr, ptr = build_cache("train", calib, fixture, ml, target)
    xva, yva, pva = build_cache("val", calib, fixture, ml, target)
    net = KeypointNet().to(dev)
    opt = torch.optim.AdamW(net.parameters(), LR, weight_decay=1e-4)
    steps = EPOCHS * int(np.ceil(len(xtr) / BATCH))
    sched = torch.optim.lr_scheduler.OneCycleLR(opt, LR, total_steps=steps)
    Xva = to_tensor(xva, dev)
    best, log = 1e9, []
    t0 = time.time()
    for ep in range(EPOCHS):
        net.train()
        perm = np.random.permutation(len(xtr))
        for i in range(0, len(perm), BATCH):
            j = perm[i:i + BATCH]
            x = augment(to_tensor(xtr[j], dev))
            y = torch.from_numpy(ytr[j]).to(dev)
            p = torch.from_numpy(ptr[j]).to(dev).float()
            uv, logit = net(x)
            kp = (F.smooth_l1_loss(uv, y, reduction="none", beta=1.0).sum(-1).mean(-1) * p).sum() / p.sum().clamp(min=1)
            loss = kp + (2.0 * F.binary_cross_entropy_with_logits(logit, p) if target == "port" else 0.0)
            opt.zero_grad()
            loss.backward()
            opt.step()
            sched.step()
        net.eval()
        with torch.no_grad():
            uv, logit = zip(*[net(Xva[i:i + 64]) for i in range(0, len(Xva), 64)])
            uv, logit = torch.cat(uv).cpu().numpy(), torch.cat(logit).cpu().numpy()
        err = np.linalg.norm(uv[pva] - yva[pva], axis=-1)
        acc = float(((logit > 0) == pva).mean()) if target == "port" else 1.0
        med, p95 = float(np.median(err)), float(np.percentile(err, 95))
        log.append({"epoch": ep, "loss": float(loss), "val_px_median": med, "val_px_p95": p95, "val_presence_acc": acc})
        print(f"ep {ep:3d} loss {float(loss):.3f} val px median {med:.3f} p95 {p95:.3f} presence {acc:.3f} "
              f"({time.time() - t0:.0f}s)", flush=True)
        if p95 < best and acc >= 0.98:
            best = p95
            torch.save({"state": net.state_dict(), "epoch": ep, "val_px_p95": p95}, MODEL_PATH[target])
    name = {"port": "m3", "plug": "p1"}[target]
    (ROOT / f"robot/reports/data/{name}_training_log.json").write_text(json.dumps(
        {"label": f"MEASUREMENT (simulation): {name.upper()} training curve; val split used for model selection only",
         "epochs": EPOCHS, "batch": BATCH, "lr": LR, "crop": CROP, "train_images": len(xtr),
         "best_val_px_p95": best, "log": log}, indent=1))


class KeypointLocalizer:
    name = "M3_keypoints"

    def __init__(self, calib, fixture, device=None):
        self.c, self.f = calib, fixture
        self.dev = device or ("cuda" if torch.cuda.is_available() else "cpu")
        self.net = KeypointNet().to(self.dev).eval()
        self.net.load_state_dict(torch.load(MODEL_PATH["port"], map_location=self.dev)["state"])
        self.ml = MarkerLocalizer(calib, fixture)
        self.obj = np.array([fixture.opening[c] for c in CORNERS])

    def __call__(self, img, prior):
        x0, y0 = crop_origin(project(self.c.K, prior, [(0, 0, 0)])[0])
        crop = take_crop(hide_marker(img, self.ml), x0, y0)
        with torch.no_grad():
            uv, logit = self.net(to_tensor(crop[None], self.dev))
        uv = uv[0].cpu().numpy().astype(np.float64) + (x0, y0)
        present = float(torch.sigmoid(logit[0]))
        if present < 0.5:
            return {"valid": False, "method": self.name, "presence": present}
        uv_u = cv2.undistortPoints(uv.reshape(-1, 1, 2), self.c.K, self.c.dist, P=self.c.K).reshape(-1, 2)
        R = prior[:3, :3]
        sol = least_squares(lambda t: (project(self.c.K, se3(R, t), self.obj) - uv_u).ravel(), prior[:3, 3])
        out = {"valid": True, "method": self.name, "T_cam_port": se3(R, sol.x), "presence": present,
               "quality": float(np.sqrt(np.mean(sol.fun ** 2) * 2))}
        ok, rv, tv = cv2.solvePnP(self.obj, uv, self.c.K, self.c.dist, flags=cv2.SOLVEPNP_IPPE)
        if ok:
            out["T_cam_port_full"] = se3(cv2.Rodrigues(rv)[0], tv)
        return out


class PlugKeypointLocalizer:
    """P1b: held-plug pose (T_cam_plug_tip) from the 4 predicted top-face corners.
    mode 'pnp': planar IPPE, solution nearest the nominal grasp.
    mode 'map': corner reprojection (CORNER_SIGMA_PX) plus the same weak grasp prior as P1a."""

    CORNER_SIGMA_PX = 1.0  # ASSUMPTION, about the validation median corner error
    GRASP_SIGMA = PlugEdgeLocalizer.GRASP_SIGMA

    def __init__(self, calib, plug, device=None, mode="pnp"):
        self.c, self.p, self.mode = calib, plug, mode
        self.name = f"P1b_plug_keypoints_{mode}"
        self.dev = device or ("cuda" if torch.cuda.is_available() else "cpu")
        self.net = KeypointNet().to(self.dev).eval()
        self.net.load_state_dict(torch.load(MODEL_PATH["plug"], map_location=self.dev)["state"])
        self.obj = np.array([plug.top_face[c] for c in PLUG_CORNERS])
        self.prior = prior_cam_plug(calib, plug)
        self.x0, self.y0 = crop_origin(project(calib.K, self.prior, [self.obj.mean(0)])[0])

    def __call__(self, img, prior=None):
        prior = self.prior if prior is None else prior
        crop = take_crop(img, self.x0, self.y0)
        with torch.no_grad():
            uv, _ = self.net(to_tensor(crop[None], self.dev))
        uv = uv[0].cpu().numpy().astype(np.float64) + (self.x0, self.y0)
        n, rvecs, tvecs, errs = cv2.solvePnPGeneric(self.obj, uv, self.c.K, self.c.dist, flags=cv2.SOLVEPNP_IPPE)
        best = min(range(n), key=lambda i: rot_deg(cv2.Rodrigues(rvecs[i])[0].T @ prior[:3, :3]))
        T_pnp = se3(cv2.Rodrigues(rvecs[best])[0], tvecs[best])
        uv_u = cv2.undistortPoints(uv.reshape(-1, 1, 2), self.c.K, self.c.dist, P=self.c.K).reshape(-1, 2)
        R0, t0 = prior[:3, :3], prior[:3, 3]

        def res(x):
            Tx = se3(cv2.Rodrigues(x[:3])[0] @ R0, t0 + x[3:])
            D = inv(prior) @ Tx
            dev = np.r_[D[:3, 3], cv2.Rodrigues(D[:3, :3])[0].ravel()] / np.array(self.GRASP_SIGMA)
            return np.r_[((project(self.c.K, Tx, self.obj) - uv_u) / self.CORNER_SIGMA_PX).ravel(), dev]

        sol = least_squares(res, np.zeros(6), x_scale=[0.01] * 3 + [5e-4] * 3)
        T_map = se3(cv2.Rodrigues(sol.x[:3])[0] @ R0, t0 + sol.x[3:])
        T = T_map if self.mode == "map" else T_pnp
        return {"valid": True, "method": self.name, "T_cam_plug_tip": T, "quality": float(errs[best]), "uv": uv}


if __name__ == "__main__":
    if sys.argv[1] == "train":
        train(sys.argv[2] if len(sys.argv) > 2 else "port")
