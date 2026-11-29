//! 3D Gaussian Splatting scenes as navigation environments.
//!
//! A scene reconstructed from photographs with 3D Gaussian Splatting (Kerbl
//! et al., SIGGRAPH 2023) is a cloud of anisotropic Gaussians, each with a
//! mean, a scale, a rotation, an opacity and a colour. [`SplatScene`] reads
//! the standard `.ply` layout those trainers write, moves it into a metric,
//! gravity-aligned frame, and turns it into the [`VoxelGrid`] the planners
//! use: a voxel is occupied when an opaque enough Gaussian's ellipsoid
//! covers it. The same Gaussians can be rendered for visualisation (see
//! `examples/splat_park.rs`).

use glam::{DMat3, DQuat, DVec2, DVec3};
use robot_foresight::ForesightError;

use crate::{HeightField, VoxelGrid};

const SH_C0: f64 = 0.282_094_791_773_878_14;

/// One Gaussian of a splat scene, in linear (not log or logit) units.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Splat {
    /// Centre (m).
    pub mean: DVec3,
    /// Standard deviations along the Gaussian's local axes (m).
    pub scale: DVec3,
    /// Orientation of the local axes.
    pub rotation: DQuat,
    /// Peak opacity in `[0, 1]`.
    pub opacity: f64,
    /// View-independent colour (the degree-0 spherical harmonic), RGB.
    pub colour: [f32; 3],
}

impl Splat {
    /// World-frame covariance `R S S^T R^T`.
    pub fn covariance(&self) -> DMat3 {
        let m = DMat3::from_quat(self.rotation) * DMat3::from_diagonal(self.scale);
        m * m.transpose()
    }
}

/// A Gaussian Splatting scene.
#[derive(Clone, Debug, Default)]
pub struct SplatScene {
    /// The Gaussians.
    pub splats: Vec<Splat>,
}

/// How [`SplatScene::occupancy`] decides that a voxel is solid.
#[derive(Clone, Copy, Debug)]
pub struct SplatOccupancy {
    /// Gaussians less opaque than this are ignored (`0..1`).
    pub min_opacity: f64,
    /// A voxel is occupied when its centre is within this many standard
    /// deviations (Mahalanobis distance) of a Gaussian, or holds its mean.
    pub sigma: f64,
    /// Gaussians whose largest axis exceeds this (m) are ignored: in a
    /// reconstruction those are sky and distant background, not obstacles.
    pub max_axis_m: f64,
    /// A voxel is occupied only when at least this many Gaussians cover it.
    /// Surfaces are covered by many overlapping Gaussians; floaters (stray
    /// blobs in free space, a common reconstruction artefact) by few.
    pub min_count: usize,
}

impl Default for SplatOccupancy {
    fn default() -> Self {
        Self {
            min_opacity: 0.5,
            sigma: 2.0,
            max_axis_m: 1.0,
            min_count: 1,
        }
    }
}

impl SplatScene {
    /// Parses a binary little-endian `.ply` in the layout written by the 3DGS
    /// reference implementation: `x y z`, `f_dc_0..2`, `opacity` (logit),
    /// `scale_0..2` (log), `rot_0..3` (`w x y z`). Other properties, such as
    /// normals and higher spherical harmonics, are skipped.
    pub fn from_ply(bytes: &[u8]) -> Result<Self, ForesightError> {
        let bad = |m: &str| ForesightError::InvalidInput(format!("splat ply: {m}"));
        let end = b"end_header\n";
        let header_len = bytes
            .windows(end.len())
            .position(|w| w == end)
            .ok_or_else(|| bad("no end_header"))?
            + end.len();
        let header = std::str::from_utf8(&bytes[..header_len]).map_err(|_| bad("header"))?;
        let mut count = None;
        let mut props: Vec<(String, usize)> = Vec::new();
        let mut in_vertex = false;
        for line in header.lines() {
            let words: Vec<&str> = line.split_whitespace().collect();
            match words.as_slice() {
                ["format", f, _] if *f != "binary_little_endian" => {
                    return Err(bad("only binary_little_endian is supported"))
                }
                ["element", "vertex", n] => {
                    count = Some(n.parse::<usize>().map_err(|_| bad("vertex count"))?);
                    in_vertex = true;
                }
                ["element", ..] => in_vertex = false,
                ["property", ty, name] if in_vertex => {
                    let size = match *ty {
                        "float" | "float32" => 4,
                        "double" | "float64" => 8,
                        "uchar" | "uint8" | "char" | "int8" => 1,
                        "short" | "ushort" | "int16" | "uint16" => 2,
                        "int" | "uint" | "int32" | "uint32" => 4,
                        _ => return Err(bad("unsupported property type")),
                    };
                    props.push(((*name).to_string(), size));
                }
                _ => {}
            }
        }
        let n = count.ok_or_else(|| bad("no vertex element"))?;
        let stride: usize = props.iter().map(|p| p.1).sum();
        let offset = |name: &str| -> Result<usize, ForesightError> {
            let mut off = 0;
            for (p, size) in &props {
                if p == name {
                    return if *size == 4 {
                        Ok(off)
                    } else {
                        Err(bad("expected float properties"))
                    };
                }
                off += size;
            }
            Err(bad(&format!("missing property {name}")))
        };
        let names = [
            "x", "y", "z", "f_dc_0", "f_dc_1", "f_dc_2", "opacity", "scale_0", "scale_1",
            "scale_2", "rot_0", "rot_1", "rot_2", "rot_3",
        ];
        let offs: Vec<usize> = names.iter().map(|n| offset(n)).collect::<Result<_, _>>()?;
        let body = &bytes[header_len..];
        if body.len() < n * stride {
            return Err(bad("truncated vertex data"));
        }
        let mut splats = Vec::with_capacity(n);
        for i in 0..n {
            let row = &body[i * stride..(i + 1) * stride];
            let f = |k: usize| {
                let o = offs[k];
                f64::from(f32::from_le_bytes([
                    row[o],
                    row[o + 1],
                    row[o + 2],
                    row[o + 3],
                ]))
            };
            let q = DQuat::from_xyzw(f(11), f(12), f(13), f(10));
            let rotation = if q.length_squared() > 0.0 {
                q.normalize()
            } else {
                DQuat::IDENTITY
            };
            let colour = [3, 4, 5].map(|k| (0.5 + SH_C0 * f(k)).clamp(0.0, 1.0) as f32);
            let s = Splat {
                mean: DVec3::new(f(0), f(1), f(2)),
                scale: DVec3::new(f(7).exp(), f(8).exp(), f(9).exp()),
                rotation,
                opacity: 1.0 / (1.0 + (-f(6)).exp()),
                colour,
            };
            if s.mean.is_finite() && s.scale.is_finite() && s.opacity.is_finite() {
                splats.push(s);
            }
        }
        Ok(Self { splats })
    }

    /// Reads a `.ply` file; see [`SplatScene::from_ply`].
    pub fn from_ply_path(path: impl AsRef<std::path::Path>) -> Result<Self, ForesightError> {
        let bytes = std::fs::read(path)
            .map_err(|e| ForesightError::InvalidInput(format!("splat ply: {e}")))?;
        Self::from_ply(&bytes)
    }

    /// Applies the similarity `p -> scale * rotation * p + translation`,
    /// e.g. to bring a reconstruction (arbitrary units, arbitrary up) into a
    /// metric frame with `z` up.
    pub fn transformed(&self, scale: f64, rotation: DQuat, translation: DVec3) -> Self {
        let splats = self
            .splats
            .iter()
            .map(|s| Splat {
                mean: scale * (rotation * s.mean) + translation,
                scale: s.scale * scale,
                rotation: (rotation * s.rotation).normalize(),
                ..*s
            })
            .collect();
        Self { splats }
    }

    /// Keeps the Gaussians whose mean satisfies `keep`.
    pub fn filtered(&self, keep: impl Fn(&Splat) -> bool) -> Self {
        Self {
            splats: self.splats.iter().copied().filter(|s| keep(s)).collect(),
        }
    }

    /// The occupancy grid with the given geometry: see [`SplatOccupancy`].
    pub fn occupancy(
        &self,
        origin_m: DVec3,
        resolution_m: f64,
        dims: [usize; 3],
        rule: SplatOccupancy,
    ) -> Result<VoxelGrid, ForesightError> {
        if !(rule.sigma > 0.0 && rule.max_axis_m > 0.0) {
            return Err(ForesightError::InvalidConfig("splat occupancy rule".into()));
        }
        let mut grid = VoxelGrid::new(origin_m, resolution_m, dims)?;
        let mut count = vec![0u32; dims[0] * dims[1] * dims[2]];
        let index = |c: [usize; 3]| (c[2] * dims[1] + c[1]) * dims[0] + c[0];
        for s in &self.splats {
            if s.opacity < rule.min_opacity || s.scale.max_element() > rule.max_axis_m {
                continue;
            }
            let mut covered = std::collections::BTreeSet::new();
            if let Some(c) = grid.cell_of(s.mean) {
                covered.insert(c);
            }
            let cov = s.covariance();
            if cov.determinant() <= 1e-30 {
                for c in covered {
                    count[index(c)] += 1;
                }
                continue;
            }
            let inv = cov.inverse();
            let half =
                DVec3::new(cov.x_axis.x, cov.y_axis.y, cov.z_axis.z).map(f64::sqrt) * rule.sigma;
            let lo = ((s.mean - half - origin_m) / resolution_m).floor();
            let hi = ((s.mean + half - origin_m) / resolution_m).floor();
            let clamp = |v: f64, d: usize| v.clamp(0.0, d as f64 - 1.0) as usize;
            if hi.x < 0.0 || hi.y < 0.0 || hi.z < 0.0 {
                for c in covered {
                    count[index(c)] += 1;
                }
                continue;
            }
            for iz in clamp(lo.z, dims[2])..=clamp(hi.z, dims[2]) {
                for iy in clamp(lo.y, dims[1])..=clamp(hi.y, dims[1]) {
                    for ix in clamp(lo.x, dims[0])..=clamp(hi.x, dims[0]) {
                        let d = grid.cell_center([ix, iy, iz]) - s.mean;
                        if d.dot(inv * d) <= rule.sigma * rule.sigma {
                            covered.insert([ix, iy, iz]);
                        }
                    }
                }
            }
            for c in covered {
                count[index(c)] += 1;
            }
        }
        for iz in 0..dims[2] {
            for iy in 0..dims[1] {
                for ix in 0..dims[0] {
                    if count[index([ix, iy, iz])] as usize >= rule.min_count.max(1) {
                        grid.set_occupied_cell([ix, iy, iz], true);
                    }
                }
            }
        }
        Ok(grid)
    }
}

impl SplatScene {
    /// The ground as a [`HeightField`], for robots that walk or drive on
    /// it: the top of the highest occupied voxel of each column of an
    /// [`SplatScene::occupancy`] grid (origin `origin_m`, `nx` x `ny`
    /// columns of `resolution_m`, from `z_min_m` to `z_max_m`). Columns with
    /// nothing in them take the mean of their filled neighbours, repeatedly,
    /// so holes in the reconstruction are bridged; a 3 x 3 median then
    /// removes single-column spikes, and a 5 x 5 mean smooths the voxel
    /// steps into slopes.
    ///
    /// # Errors
    ///
    /// As [`SplatScene::occupancy`], or when no column is occupied.
    #[allow(clippy::too_many_arguments)]
    pub fn height_field(
        &self,
        origin_m: DVec2,
        resolution_m: f64,
        nx: usize,
        ny: usize,
        z_min_m: f64,
        z_max_m: f64,
        rule: SplatOccupancy,
    ) -> Result<HeightField, ForesightError> {
        let nz = ((z_max_m - z_min_m) / resolution_m).ceil().max(1.0) as usize;
        let grid = self.occupancy(origin_m.extend(z_min_m), resolution_m, [nx, ny, nz], rule)?;
        let mut z: Vec<Option<f64>> = (0..nx * ny)
            .map(|i| {
                let (ix, iy) = (i % nx, i / nx);
                (0..nz)
                    .rev()
                    .find(|&iz| grid.is_occupied_cell([ix, iy, iz]))
                    .map(|iz| z_min_m + (iz as f64 + 1.0) * resolution_m)
            })
            .collect();
        if z.iter().all(Option::is_none) {
            return Err(ForesightError::InvalidInput(
                "no ground in the splats".into(),
            ));
        }
        while z.iter().any(Option::is_none) {
            let prev = z.clone();
            for i in 0..nx * ny {
                if prev[i].is_some() {
                    continue;
                }
                let (ix, iy) = ((i % nx) as i64, (i / nx) as i64);
                let around: Vec<f64> = [(-1, 0), (1, 0), (0, -1), (0, 1)]
                    .iter()
                    .filter_map(|(dx, dy)| {
                        let (jx, jy) = (ix + dx, iy + dy);
                        (jx >= 0 && jy >= 0 && jx < nx as i64 && jy < ny as i64)
                            .then(|| prev[(jy * nx as i64 + jx) as usize])
                            .flatten()
                    })
                    .collect();
                if !around.is_empty() {
                    z[i] = Some(around.iter().sum::<f64>() / around.len() as f64);
                }
            }
        }
        let filled: Vec<f64> = z.into_iter().map(|v| v.unwrap_or(z_min_m)).collect();
        let median: Vec<f64> = (0..nx * ny)
            .map(|i| {
                let (ix, iy) = ((i % nx) as i64, (i / nx) as i64);
                let mut w: Vec<f64> = (-1..=1)
                    .flat_map(|dy| (-1..=1).map(move |dx| (ix + dx, iy + dy)))
                    .filter(|&(x, y)| x >= 0 && y >= 0 && x < nx as i64 && y < ny as i64)
                    .map(|(x, y)| filled[(y * nx as i64 + x) as usize])
                    .collect();
                w.sort_by(f64::total_cmp);
                w[w.len() / 2]
            })
            .collect();
        // Heights come in voxel-sized steps; a 5 x 5 mean turns them into
        // slopes a robot's footprint would feel.
        let mean: Vec<f64> = (0..nx * ny)
            .map(|i| {
                let (ix, iy) = ((i % nx) as i64, (i / nx) as i64);
                let w: Vec<f64> = (-2..=2)
                    .flat_map(|dy| (-2..=2).map(move |dx| (ix + dx, iy + dy)))
                    .filter(|&(x, y)| x >= 0 && y >= 0 && x < nx as i64 && y < ny as i64)
                    .map(|(x, y)| median[(y * nx as i64 + x) as usize])
                    .collect();
                w.iter().sum::<f64>() / w.len() as f64
            })
            .collect();
        HeightField::new(origin_m, resolution_m, nx, ny, mean)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn ply(rows: &[[f32; 14]]) -> Vec<u8> {
        let names = [
            "x", "y", "z", "f_dc_0", "f_dc_1", "f_dc_2", "opacity", "scale_0", "scale_1",
            "scale_2", "rot_0", "rot_1", "rot_2", "rot_3",
        ];
        let mut out = format!(
            "ply\nformat binary_little_endian 1.0\nelement vertex {}\nproperty float nx\n",
            rows.len()
        );
        for n in names {
            out += &format!("property float {n}\n");
        }
        out += "end_header\n";
        let mut bytes = out.into_bytes();
        for r in rows {
            bytes.extend(0f32.to_le_bytes());
            for v in r {
                bytes.extend(v.to_le_bytes());
            }
        }
        bytes
    }

    #[test]
    fn reads_the_reference_layout() {
        let a = [
            1.0,
            2.0,
            3.0,
            0.0,
            0.0,
            0.0,
            0.0,
            0.1f32.ln(),
            0.2f32.ln(),
            0.3f32.ln(),
            1.0,
            0.0,
            0.0,
            0.0,
        ];
        let scene = SplatScene::from_ply(&ply(&[a])).unwrap();
        let s = scene.splats[0];
        assert_eq!(s.mean, DVec3::new(1.0, 2.0, 3.0));
        assert!((s.opacity - 0.5).abs() < 1e-9);
        assert!((s.scale - DVec3::new(0.1, 0.2, 0.3)).length() < 1e-6);
        assert!((s.colour[0] - 0.5).abs() < 1e-6);
        assert!(SplatScene::from_ply(b"ply\nformat ascii 1.0\nend_header\n").is_err());
    }

    #[test]
    fn opaque_gaussians_fill_their_ellipsoid_only() {
        // A flat, opaque disc (1 m x 1 m x 1 cm) and a faint blob.
        let disc = [
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
            5.0,
            0.5f32.ln(),
            0.5f32.ln(),
            0.01f32.ln(),
            1.0,
            0.0,
            0.0,
            0.0,
        ];
        let faint = [
            2.0,
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
            -5.0,
            0.5f32.ln(),
            0.5f32.ln(),
            0.5f32.ln(),
            1.0,
            0.0,
            0.0,
            0.0,
        ];
        let scene = SplatScene::from_ply(&ply(&[disc, faint])).unwrap();
        let grid = scene
            .occupancy(
                DVec3::splat(-3.05),
                0.1,
                [61, 61, 61],
                SplatOccupancy::default(),
            )
            .unwrap();
        let occ = |p: DVec3| grid.is_occupied_cell(grid.cell_of(p).unwrap());
        assert!(occ(DVec3::ZERO));
        assert!(occ(DVec3::new(0.8, 0.0, 0.0)));
        assert!(!occ(DVec3::new(0.0, 0.0, 0.3)), "the disc is thin");
        assert!(
            !occ(DVec3::new(2.0, 0.0, 0.0)),
            "faint Gaussians are not obstacles"
        );
    }

    #[test]
    fn lone_gaussians_can_be_ignored() {
        let blob = |x: f32| {
            [
                x,
                0.0,
                0.0,
                0.0,
                0.0,
                0.0,
                5.0,
                0.05f32.ln(),
                0.05f32.ln(),
                0.05f32.ln(),
                1.0,
                0.0,
                0.0,
                0.0,
            ]
        };
        // Three overlapping Gaussians at the origin, one lone one at x = 1.
        let scene =
            SplatScene::from_ply(&ply(&[blob(0.0), blob(0.01), blob(-0.01), blob(1.0)])).unwrap();
        let rule = SplatOccupancy {
            min_count: 2,
            ..SplatOccupancy::default()
        };
        let grid = scene
            .occupancy(DVec3::splat(-2.05), 0.1, [41, 41, 41], rule)
            .unwrap();
        let occ = |p: DVec3| grid.is_occupied_cell(grid.cell_of(p).unwrap());
        assert!(occ(DVec3::ZERO));
        assert!(!occ(DVec3::X), "a lone Gaussian is a floater");
    }

    #[test]
    fn height_field_follows_the_top_surface() {
        // A flat floor of small Gaussians at z = 0 with a block on it.
        let mut rows = Vec::new();
        for i in 0..20 {
            for j in 0..20 {
                let (x, y) = (i as f32 * 0.1, j as f32 * 0.1);
                let z = if (0.5..1.5).contains(&x) && (0.5..1.5).contains(&y) {
                    0.5
                } else {
                    0.0
                };
                for dz in [0.0, 0.01, 0.02] {
                    rows.push([
                        x,
                        y,
                        z + dz,
                        0.0,
                        0.0,
                        0.0,
                        5.0,
                        0.05f32.ln(),
                        0.05f32.ln(),
                        0.02f32.ln(),
                        1.0,
                        0.0,
                        0.0,
                        0.0,
                    ]);
                }
            }
        }
        let scene = SplatScene::from_ply(&ply(&rows)).unwrap();
        let rule = SplatOccupancy {
            min_count: 2,
            ..SplatOccupancy::default()
        };
        let field = scene
            .height_field(DVec2::ZERO, 0.1, 20, 20, -0.25, 1.0, rule)
            .unwrap();
        let floor = field.height_at(DVec2::new(0.15, 0.15)).unwrap();
        let block = field.height_at(DVec2::new(1.0, 1.0)).unwrap();
        assert!(floor.abs() < 0.11, "{floor}");
        assert!((block - 0.55).abs() < 0.11, "{block}");
    }

    #[test]
    fn transform_is_a_similarity() {
        let a = [
            1.0,
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
            0.1f32.ln(),
            0.1f32.ln(),
            0.1f32.ln(),
            1.0,
            0.0,
            0.0,
            0.0,
        ];
        let scene = SplatScene::from_ply(&ply(&[a])).unwrap();
        let q = DQuat::from_rotation_z(std::f64::consts::FRAC_PI_2);
        let t = scene.transformed(2.0, q, DVec3::Z);
        assert!((t.splats[0].mean - DVec3::new(0.0, 2.0, 1.0)).length() < 1e-9);
        assert!((t.splats[0].scale - DVec3::splat(0.2)).length() < 1e-6);
    }
}
