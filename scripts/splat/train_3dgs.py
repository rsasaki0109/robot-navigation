"""Minimal 3D Gaussian Splatting trainer that runs on a CPU.

Follows Kerbl et al., "3D Gaussian Splatting for Real-Time Radiance Field
Rendering" (SIGGRAPH 2023): Gaussians initialised from COLMAP points, EWA
projection, front-to-back alpha compositing, L1 + D-SSIM loss, and
clone/split/prune densification. The rasteriser is plain PyTorch over
(gaussian, pixel) pairs instead of CUDA tiles, so it is slow; it is meant
for low resolutions and a few thousand iterations.

    python train_3dgs.py DATA_DIR OUT.ply --width 320 --iters 3000

DATA_DIR holds images/ and sparse/0/{cameras,images,points3D}.bin. The
output .ply uses the standard 3DGS layout (x y z, f_dc_*, f_rest_*,
opacity, scale_*, rot_*), so common splat viewers open it too.
"""

import argparse
import json
import math
import struct
import time
from pathlib import Path

import numpy as np
import torch
import torch.nn.functional as F
from PIL import Image

C0 = 0.28209479177387814
C1 = 0.4886025119029199


# ------------------------------------------------------------------ COLMAP

def read_cameras(path):
    cams = {}
    with open(path, "rb") as f:
        (n,) = struct.unpack("<Q", f.read(8))
        for _ in range(n):
            cid, model, w, h = struct.unpack("<iiQQ", f.read(24))
            npar = {0: 3, 1: 4, 2: 4, 3: 5, 4: 8}[model]
            p = struct.unpack("<" + "d" * npar, f.read(8 * npar))
            if model == 0:  # SIMPLE_PINHOLE
                fx = fy = p[0]
                cx, cy = p[1], p[2]
            elif model == 1:  # PINHOLE
                fx, fy, cx, cy = p
            else:  # radial models: ignore distortion
                fx = fy = p[0]
                cx, cy = p[1], p[2]
            cams[cid] = (w, h, fx, fy, cx, cy)
    return cams


def read_images(path):
    out = []
    with open(path, "rb") as f:
        (n,) = struct.unpack("<Q", f.read(8))
        for _ in range(n):
            iid = struct.unpack("<i", f.read(4))[0]
            q = struct.unpack("<4d", f.read(32))
            t = struct.unpack("<3d", f.read(24))
            cid = struct.unpack("<i", f.read(4))[0]
            name = b""
            while (c := f.read(1)) != b"\0":
                name += c
            (npts,) = struct.unpack("<Q", f.read(8))
            f.read(24 * npts)
            out.append((iid, q, t, cid, name.decode()))
    return sorted(out, key=lambda x: x[4])


def read_points(path):
    xyz, rgb = [], []
    with open(path, "rb") as f:
        (n,) = struct.unpack("<Q", f.read(8))
        for _ in range(n):
            f.read(8)
            xyz.append(struct.unpack("<3d", f.read(24)))
            rgb.append(struct.unpack("<3B", f.read(3)))
            f.read(8)
            (tl,) = struct.unpack("<Q", f.read(8))
            f.read(8 * tl)
    return np.array(xyz, np.float32), np.array(rgb, np.float32) / 255.0


def qvec_to_rot(q):
    w, x, y, z = q
    return np.array([
        [1 - 2 * y * y - 2 * z * z, 2 * x * y - 2 * w * z, 2 * x * z + 2 * w * y],
        [2 * x * y + 2 * w * z, 1 - 2 * x * x - 2 * z * z, 2 * y * z - 2 * w * x],
        [2 * x * z - 2 * w * y, 2 * y * z + 2 * w * x, 1 - 2 * x * x - 2 * y * y],
    ], np.float32)


def load_views(data, width):
    cams = read_cameras(data / "sparse/0/cameras.bin")
    views = []
    for _, q, t, cid, name in read_images(data / "sparse/0/images.bin"):
        w0, h0, fx, fy, cx, cy = cams[cid]
        img = Image.open(data / "images" / name).convert("RGB")
        s = width / w0
        h = round(h0 * s)
        img = img.resize((width, h), Image.LANCZOS)
        views.append({
            "name": name,
            "R": torch.tensor(qvec_to_rot(q)),
            "t": torch.tensor(t, dtype=torch.float32),
            "K": (fx * s, fy * s, cx * s, cy * s),
            "W": width,
            "H": h,
            "img": torch.tensor(np.asarray(img), dtype=torch.float32) / 255.0,
        })
    return views


# ------------------------------------------------------------------ model

def quat_to_rot(q):
    q = F.normalize(q, dim=-1)
    w, x, y, z = q.unbind(-1)
    return torch.stack([
        1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y),
        2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x),
        2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y),
    ], -1).reshape(-1, 3, 3)


class Gaussians:
    names = ["means", "log_scales", "quats", "opacity", "sh0", "sh1"]

    def __init__(self, xyz, rgb):
        n = len(xyz)
        x = torch.tensor(xyz)
        # Initial scale: mean distance to the 3 nearest points.
        d = torch.empty(n)
        for i in range(0, n, 1024):
            dist = torch.cdist(x[i:i + 1024], x)
            d[i:i + 1024] = dist.topk(4, largest=False).values[:, 1:].mean(1)
        self.p = {
            "means": x.clone(),
            "log_scales": torch.log(d.clamp(1e-4, 1.0))[:, None].repeat(1, 3),
            "quats": torch.tensor([[1.0, 0, 0, 0]]).repeat(n, 1),
            "opacity": torch.full((n,), math.log(0.1 / 0.9)),
            "sh0": (torch.tensor(rgb) - 0.5) / C0,
            "sh1": torch.zeros(n, 3, 3),
        }
        for v in self.p.values():
            v.requires_grad_(True)

    def __len__(self):
        return len(self.p["means"])


def render(g, view, bg, max_radius=48, sh_degree=1):
    """Differentiable render of one view. Returns image (H, W, 3) and the
    screen-space means of the visible Gaussians (for densification)."""
    W, H = view["W"], view["H"]
    fx, fy, cx, cy = view["K"]
    R, t = view["R"], view["t"]
    means = g.p["means"]
    pc = means @ R.T + t
    z = pc[:, 2]
    vis = z > 0.05
    idx = vis.nonzero().squeeze(1)
    pc, z = pc[idx], z[idx]
    x, y = pc[:, 0], pc[:, 1]
    uv = torch.stack([fx * x / z + cx, fy * y / z + cy], -1)
    if uv.requires_grad:
        uv.retain_grad()

    scales = torch.exp(g.p["log_scales"][idx])
    Rg = quat_to_rot(g.p["quats"][idx])
    M = Rg * scales[:, None, :]
    cov3 = M @ M.transpose(1, 2)
    # Clamp like the reference implementation to keep J stable at the edges.
    lim_x, lim_y = 1.3 * (W / 2) / fx, 1.3 * (H / 2) / fy
    xz = (x / z).clamp(-lim_x, lim_x)
    yz = (y / z).clamp(-lim_y, lim_y)
    zero = torch.zeros_like(z)
    J = torch.stack([
        fx / z, zero, -fx * xz / z,
        zero, fy / z, -fy * yz / z,
    ], -1).reshape(-1, 2, 3)
    T = J @ R
    cov2 = T @ cov3 @ T.transpose(1, 2)
    a = cov2[:, 0, 0] + 0.3
    b = cov2[:, 0, 1]
    c = cov2[:, 1, 1] + 0.3
    det = a * c - b * b
    mid = 0.5 * (a + c)
    lam = mid + torch.sqrt((mid * mid - det).clamp(min=0.1))
    radius = torch.ceil(3.0 * torch.sqrt(lam)).detach()

    with torch.no_grad():
        on = (det > 0) & (radius > 0) & (uv[:, 0] + radius > 0) & (uv[:, 0] - radius < W) \
            & (uv[:, 1] + radius > 0) & (uv[:, 1] - radius < H)
        radius = radius.clamp(max=max_radius)
    sel = on.nonzero().squeeze(1)
    if len(sel) == 0:
        return bg.expand(H, W, 3).clone(), uv, idx, torch.zeros(len(idx))

    u = uv[sel]
    ia, ib, ic = c[sel] / det[sel], -b[sel] / det[sel], a[sel] / det[sel]
    op = torch.sigmoid(g.p["opacity"][idx[sel]])

    # Colour from degree-1 spherical harmonics.
    cam_pos = -R.T @ t
    dirs = F.normalize(means[idx[sel]] - cam_pos, dim=-1)
    rgb = C0 * g.p["sh0"][idx[sel]] + 0.5
    if sh_degree >= 1:
        sh1 = g.p["sh1"][idx[sel]]
        dx, dy, dz = dirs[:, 0:1], dirs[:, 1:2], dirs[:, 2:3]
        rgb = rgb - C1 * dy * sh1[:, 0] + C1 * dz * sh1[:, 1] - C1 * dx * sh1[:, 2]
    rgb = rgb.clamp(min=0.0)

    # (gaussian, pixel) pairs over each Gaussian's clipped bounding box.
    with torch.no_grad():
        r = radius[sel]
        x0 = (u[:, 0] - r).floor().clamp(0, W - 1).long()
        x1 = (u[:, 0] + r).ceil().clamp(0, W - 1).long()
        y0 = (u[:, 1] - r).floor().clamp(0, H - 1).long()
        y1 = (u[:, 1] + r).ceil().clamp(0, H - 1).long()
        bw, bh = x1 - x0 + 1, y1 - y0 + 1
        counts = bw * bh
        gi = torch.repeat_interleave(torch.arange(len(sel)), counts)
        start = torch.cumsum(counts, 0) - counts
        local = torch.arange(int(counts.sum())) - start[gi]
        px = x0[gi] + local % bw[gi]
        py = y0[gi] + local // bw[gi]
    dx = px.float() + 0.5 - u[gi, 0]
    dy = py.float() + 0.5 - u[gi, 1]
    power = -0.5 * (ia[gi] * dx * dx + 2 * ib[gi] * dx * dy + ic[gi] * dy * dy)
    alpha = (op[gi] * torch.exp(power.clamp(max=0.0))).clamp(max=0.99)
    with torch.no_grad():
        keep = alpha > 1.0 / 255.0
    gi, px, py, alpha = gi[keep], px[keep], py[keep], alpha[keep]
    pix = py * W + px
    with torch.no_grad():
        rank = torch.empty(len(sel), dtype=torch.long)
        rank[torch.argsort(z[sel])] = torch.arange(len(sel))
        order = torch.argsort(pix * len(sel) + rank[gi])
    gi, pix, alpha = gi[order], pix[order], alpha[order]
    # Front-to-back transmittance as a segmented exclusive cumulative sum
    # of log(1 - alpha) per pixel.
    la = torch.log1p(-alpha)
    cs = torch.cumsum(la, 0)
    excl = cs - la
    with torch.no_grad():
        first = torch.ones_like(pix, dtype=torch.bool)
        first[1:] = pix[1:] != pix[:-1]
        seg = torch.cumsum(first.long(), 0) - 1
        seg_start = first.nonzero().squeeze(1)
    base = excl[seg_start][seg]
    trans = torch.exp(excl - base)
    w = alpha * trans
    img = torch.zeros(H * W, 3).index_add(0, pix, w[:, None] * rgb[gi])
    acc = torch.zeros(H * W).index_add(0, pix, w)
    img = img + (1.0 - acc)[:, None] * bg
    return img.reshape(H, W, 3), uv, idx, on.float()


# ------------------------------------------------------------------ loss

def ssim(x, y):
    x = x.permute(2, 0, 1)[None]
    y = y.permute(2, 0, 1)[None]
    k = torch.exp(-((torch.arange(11) - 5.0) ** 2) / (2 * 1.5 ** 2))
    k = (k[:, None] * k[None, :]) / k.sum() ** 2
    k = k.expand(3, 1, 11, 11)
    f = lambda v: F.conv2d(v, k, padding=5, groups=3)
    mx, my = f(x), f(y)
    sxx = f(x * x) - mx * mx
    syy = f(y * y) - my * my
    sxy = f(x * y) - mx * my
    c1, c2 = 0.01 ** 2, 0.03 ** 2
    s = ((2 * mx * my + c1) * (2 * sxy + c2)) / ((mx * mx + my * my + c1) * (sxx + syy + c2))
    return s.mean()


def psnr(x, y):
    return float(-10 * torch.log10(((x - y) ** 2).mean()))


# ------------------------------------------------------------------ train

def make_optim(g, extent):
    lr = {"means": 1.6e-4 * extent, "log_scales": 5e-3, "quats": 1e-3,
          "opacity": 5e-2, "sh0": 2.5e-3, "sh1": 2.5e-3 / 20}
    return torch.optim.Adam([{"params": [g.p[k]], "lr": lr[k], "name": k} for k in g.names],
                            eps=1e-15), lr["means"]


def rebuild(g, opt, keep, extra):
    """Keep rows `keep`, append rows `extra` (dict of tensors), carrying
    Adam state for kept rows and zeros for new ones."""
    for group in opt.param_groups:
        k = group["name"]
        old = group["params"][0]
        new = torch.cat([old.detach()[keep], extra[k]]).requires_grad_(True)
        st = opt.state.pop(old, None)
        if st:
            pad = torch.zeros((len(extra[k]),) + old.shape[1:])
            st["exp_avg"] = torch.cat([st["exp_avg"][keep], pad])
            st["exp_avg_sq"] = torch.cat([st["exp_avg_sq"][keep], pad])
            opt.state[new] = st
        group["params"][0] = new
        g.p[k] = new


def densify(g, opt, grad_acc, grad_cnt, extent, frac, max_n):
    with torch.no_grad():
        avg = grad_acc / grad_cnt.clamp(min=1)
        n = len(g)
        op = torch.sigmoid(g.p["opacity"])
        prune = (op < 0.005) | (torch.exp(g.p["log_scales"]).max(1).values > 0.5 * extent)
        room = max(0, max_n - n)
        k = min(int(frac * n), room // 2)
        grow = torch.zeros(n, dtype=torch.bool)
        if k > 0:
            grow[avg.topk(k).indices] = True
        grow &= avg > 0
        big = torch.exp(g.p["log_scales"]).max(1).values > 0.01 * extent
        clone, split = grow & ~big, grow & big
        extra = {key: [] for key in g.names}
        for key in g.names:
            extra[key].append(g.p[key][clone])
        # Split: two children sampled from the parent, scales / 1.6.
        si = split.nonzero().squeeze(1)
        if len(si):
            s = torch.exp(g.p["log_scales"][si])
            Rg = quat_to_rot(g.p["quats"][si])
            for _ in range(2):
                off = (Rg @ (torch.randn_like(s) * s)[..., None]).squeeze(-1)
                extra["means"].append(g.p["means"][si] + off)
                extra["log_scales"].append(g.p["log_scales"][si] - math.log(1.6))
                for key in ["quats", "opacity", "sh0", "sh1"]:
                    extra[key].append(g.p[key][si])
        extra = {k: torch.cat(v) for k, v in extra.items()}
        keep = ~(prune | split)
        rebuild(g, opt, keep, extra)
    return int(clone.sum()), int(split.sum()), int(prune.sum())


def save_ply(g, path):
    with torch.no_grad():
        n = len(g)
        cols = [g.p["means"], torch.zeros(n, 3), g.p["sh0"],
                g.p["sh1"].transpose(1, 2).reshape(n, -1),  # f_rest grouped by channel
                g.p["opacity"][:, None], g.p["log_scales"], F.normalize(g.p["quats"], dim=-1)]
        data = torch.cat(cols, 1).numpy().astype(np.float32)
    names = ["x", "y", "z", "nx", "ny", "nz", "f_dc_0", "f_dc_1", "f_dc_2"] + \
        [f"f_rest_{i}" for i in range(9)] + ["opacity", "scale_0", "scale_1", "scale_2",
                                            "rot_0", "rot_1", "rot_2", "rot_3"]
    header = "ply\nformat binary_little_endian 1.0\nelement vertex %d\n" % n + \
        "".join(f"property float {p}\n" for p in names) + "end_header\n"
    with open(path, "wb") as f:
        f.write(header.encode())
        f.write(data.tobytes())


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("data", type=Path)
    ap.add_argument("out", type=Path)
    ap.add_argument("--width", type=int, default=320)
    ap.add_argument("--iters", type=int, default=3000)
    ap.add_argument("--max-gaussians", type=int, default=250_000)
    ap.add_argument("--seed", type=int, default=0)
    args = ap.parse_args()
    torch.manual_seed(args.seed)
    views = load_views(args.data, args.width)
    test = views[::8]
    train = [v for i, v in enumerate(views) if i % 8]
    xyz, rgb = read_points(args.data / "sparse/0/points3D.bin")
    centres = torch.stack([-v["R"].T @ v["t"] for v in views])
    extent = float((centres - centres.mean(0)).norm(dim=1).max()) * 1.1
    g = Gaussians(xyz, rgb)
    opt, lr_means0 = make_optim(g, extent)
    print(f"{len(train)} train / {len(test)} test views at {views[0]['W']}x{views[0]['H']}, "
          f"{len(g)} initial Gaussians, extent {extent:.2f}", flush=True)
    grad_acc = torch.zeros(len(g))
    grad_cnt = torch.zeros(len(g))
    densify_until = int(0.6 * args.iters)
    log = []
    t0 = time.time()
    for it in range(1, args.iters + 1):
        # Exponential decay of the position learning rate.
        frac = it / args.iters
        for group in opt.param_groups:
            if group["name"] == "means":
                group["lr"] = lr_means0 * (0.01 ** frac)
        v = train[torch.randint(len(train), ()).item()]
        bg = torch.rand(3)
        img, uv, idx, on = render(g, v, bg, sh_degree=0 if it < 500 else 1)
        loss = 0.8 * (img - v["img"]).abs().mean() + 0.2 * (1 - ssim(img, v["img"]))
        loss.backward()
        with torch.no_grad():
            if uv.grad is not None and it <= densify_until:
                gn = uv.grad.norm(dim=1)
                grad_acc.index_add_(0, idx, gn * (on > 0))
                grad_cnt.index_add_(0, idx, on)
        opt.step()
        opt.zero_grad(set_to_none=True)
        if it % 100 == 0 and 300 <= it <= densify_until:
            c, s, p = densify(g, opt, grad_acc, grad_cnt, extent, 0.05, args.max_gaussians)
            grad_acc = torch.zeros(len(g))
            grad_cnt = torch.zeros(len(g))
            print(f"  densify: +{c} clone, {s} split, -{p} pruned -> {len(g)}", flush=True)
        if it % 50 == 0:
            el = time.time() - t0
            print(f"it {it} loss {loss.item():.4f} n={len(g)} {el / it:.2f}s/it", flush=True)
        if it % 1000 == 0 or it == args.iters:
            save_ply(g, args.out)
    with torch.no_grad():
        scores = [psnr(render(g, v, torch.zeros(3))[0], v["img"]) for v in test]
    report = {"scene": str(args.data), "train_views": len(train), "test_views": len(test),
              "width": args.width, "iters": args.iters, "gaussians": len(g),
              "test_psnr_db": round(float(np.mean(scores)), 2),
              "minutes": round((time.time() - t0) / 60, 1)}
    print(json.dumps(report), flush=True)
    args.out.with_suffix(".json").write_text(json.dumps(report, indent=2) + "\n")
    # A test-view comparison image: ground truth | render.
    v = test[0]
    with torch.no_grad():
        im = render(g, v, torch.zeros(3))[0]
    both = torch.cat([v["img"], im.clamp(0, 1)], 1)
    Image.fromarray((both.numpy() * 255).astype(np.uint8)).save(args.out.with_suffix(".test.png"))


if __name__ == "__main__":
    main()
