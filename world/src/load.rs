// Brief 6b (physics, 2026-12-17), ported from bce9054 per HANDOFF 75f08f5.
use super::*;
use serde_json::Value;
use sha2::{Digest, Sha256};
use std::{
    fs,
    io::Read,
    path::{Component, Path},
};
type R<T> = Result<T, String>;
fn int(a: &Value) -> R<usize> {
    a.as_u64()
        .and_then(|v| v.try_into().ok())
        .ok_or("expected nonnegative integer".into())
}
fn xy(a: &Value) -> R<[f64; 2]> {
    if a.as_array().map(Vec::len) != Some(2) {
        return Err("origin must have two coordinates".into());
    }
    Ok([
        a[0].as_f64().ok_or("bad east")?,
        a[1].as_f64().ok_or("bad north")?,
    ])
}
fn dims(a: &Value) -> R<[usize; 2]> {
    if a.as_array().map(Vec::len) != Some(2) {
        return Err("wrong dimensions".into());
    }
    Ok([int(&a[0])?, int(&a[1])?])
}
fn read(root: &Path, name: &str, s: &Value) -> R<Vec<u8>> {
    let rel = Path::new(name);
    if rel.components().any(|c| !matches!(c, Component::Normal(_)))
        || name.contains([':', char::from(92)])
    {
        return Err("invalid path".into());
    }
    let path = root.join(rel).canonicalize().map_err(|e| e.to_string())?;
    if !path.starts_with(root) || !path.is_file() {
        return Err("outside package".into());
    }
    let n = int(&s["bytes"])?;
    if n > 1024 * 1024 * 1024 || fs::metadata(&path).map_err(|e| e.to_string())?.len() != n as u64 {
        return Err("wrong file size".into());
    }
    let mut buf = Vec::new();
    fs::File::open(path)
        .map_err(|e| e.to_string())?
        .take(n as u64 + 1)
        .read_to_end(&mut buf)
        .map_err(|e| e.to_string())?;
    if buf.len() != n {
        return Err("size changed".into());
    }
    if format!("{:08x}", crc32fast::hash(&buf)) != s["crc32"] {
        return Err("CRC32 mismatch".into());
    }
    if format!("{:x}", Sha256::digest(&buf)) != s["sha256"] {
        return Err("SHA-256 mismatch".into());
    }
    Ok(buf)
}
fn numbers(raw: &[u8], wide: bool) -> impl Iterator<Item = f64> + '_ {
    raw.chunks_exact(if wide { 8 } else { 4 }).map(move |q| {
        if wide {
            f64::from_le_bytes(q.try_into().unwrap())
        } else {
            f32::from_le_bytes(q.try_into().unwrap()) as f64
        }
    })
}
fn verify_grid(s: &Value, d: [usize; 2], origin: [f64; 2], step: f64) -> R<()> {
    if dims(&s["dimensions"])? != d
        || xy(&s["origin"])? != origin
        || s["spacing"].as_f64() != Some(step)
    {
        return Err("wrong dimensions, origin or spacing".into());
    }
    Ok(())
}
impl World {
    pub fn open(path: impl AsRef<Path>) -> R<Self> {
        let root = path
            .as_ref()
            .canonicalize()
            .map_err(|e| format!("package path {e}"))?;
        let bytes =
            fs::read(root.join("manifest.json")).map_err(|e| format!("manifest.json {e}"))?;
        let mut meta: Value =
            serde_json::from_slice(&bytes).map_err(|e| format!("manifest.json {e}"))?;
        let schema = match meta["schema"].as_str() {
            Some("edge.cottonwood/1") => 1,
            Some("edge.cottonwood/2") => 2,
            _ => return Err("manifest.json unknown schema".into()),
        };
        let expected = meta
            .as_object_mut()
            .unwrap()
            .remove("content_sha256")
            .ok_or("manifest.json missing hash")?;
        let hash = Sha256::digest(serde_json::to_vec(&meta).map_err(|e| e.to_string())?);
        if expected != format!("{hash:x}") {
            return Err("manifest.json package hash mismatch".into());
        }
        let files = meta["files"].as_object().ok_or("manifest.json files")?;
        let surf = "surface.ctl.f64";
        let cover = if schema == 1 {
            "cover.ctl.f64"
        } else {
            "cover.ctl.f32"
        };
        for f in [surf, cover, "snowclass.u8", "obstacles.bin", "relief.bin"] {
            if !files.contains_key(f) {
                return Err(format!("{f} missing from manifest"));
            }
        }
        let a = &files[surf];
        let [nx, ny] = dims(&a["dimensions"]).map_err(|e| format!("{surf} {e}"))?;
        let origin = xy(&a["origin"]).map_err(|e| format!("{surf} {e}"))?;
        let step = a["spacing"].as_f64().ok_or("surface.ctl.f64 spacing")?;
        if !(4..=32768).contains(&nx) || !(4..=32768).contains(&ny) || step != 2. {
            return Err(format!("{surf} invalid dimensions or spacing"));
        }
        let base = [origin[0] + step, origin[1] + step];
        let tiles = [(nx - 3).div_ceil(128), (ny - 3).div_ceil(128)];
        let grid = Grid {
            origin: base,
            nx: nx - 2,
            ny: ny - 2,
            step,
            tiles,
        };
        let mut field = None;
        let mut depth = None;
        let mut objects = None;
        let mut features = None;
        let mut map = None;
        let mut package_zero = false;
        for (name, s) in files {
            let one = || -> R<Vec<u8>> {
                let raw = read(&root, name, s)?;
                match name.as_str() {
                    "obstacles.bin" | "relief.bin" => {
                        verify_grid(s, tiles, base, 256.)?;
                        if name == "obstacles.bin"
                            && schema == 2
                            && (s["record_bytes"] != 104
                                || s["materials"]
                                    != serde_json::json!({"1":"rock","2":"wood","3":"steel","4":"polyethylene","5":"painted wood"}))
                        {
                            return Err("unknown material or obstacle layout".into());
                        }
                    }
                    "preview.f64" => {
                        if raw.len() != 24
                            || s["dimensions"] != serde_json::json!([3])
                            || numbers(&raw, true).any(|v| !v.is_finite())
                        {
                            return Err("invalid preview".into());
                        }
                    }
                    _ => {
                        let (d, at, h) = if name == surf || name == cover {
                            ([nx, ny], origin, step)
                        } else if name == "snowclass.u8" {
                            ([(nx - 3) / 2 + 1, (ny - 3) / 2 + 1], base, 4.)
                        } else if name == "subdivisions.u8" {
                            ([nx - 3, ny - 3], base, step)
                        } else if name == "exposed.u8" || name.starts_with("exposure/") {
                            ([nx - 2, ny - 2], base, step)
                        } else {
                            return Err("unsupported payload".into());
                        };
                        verify_grid(s, d, at, h)?;
                        let fmt = name.rsplit('.').next().unwrap();
                        let width = match fmt {
                            "f64" => 8,
                            "f32" => 4,
                            "u8" => 1,
                            _ => return Err("invalid format".into()),
                        };
                        if s["format"] != fmt || raw.len() != width * d[0] * d[1] {
                            return Err("wrong dimensions or format".into());
                        }
                        if width > 1 && numbers(&raw, width == 8).any(|v| !v.is_finite()) {
                            return Err("non-finite value".into());
                        }
                    }
                }
                Ok(raw)
            };
            let raw = one().map_err(|e| format!("{name} {e}"))?;
            if name == surf || name == cover {
                let values: Vec<f64> = numbers(&raw, name.ends_with("f64")).collect();
                if name == cover && values.iter().any(|&x| x < 0.) {
                    return Err(format!("{name} negative cover control"));
                }
                drop(raw);
                let q = Arc::new(HeightField::new(nx, ny, step, values));
                if name == surf {
                    field = Some(q)
                } else {
                    depth = Some(Cover::new(origin, q))
                }
            } else if name == "snowclass.u8" {
                let list = s["palette"]
                    .as_array()
                    .ok_or("snowclass.u8 missing palette")?;
                if list.is_empty()
                    || list.len() >= 255
                    || raw.iter().any(|&v| v as usize >= list.len())
                {
                    return Err("snowclass.u8 invalid palette index".into());
                }
                let mut palette = list
                    .iter()
                    .map(|v| {
                        palette::preset(v.as_str().unwrap_or(""))
                            .ok_or_else(|| format!("snowclass.u8 unsupported preset {v}"))
                    })
                    .collect::<R<Vec<_>>>()?;
                // Stuben is core class 0. Preserve the legacy package offset for older maps.
                package_zero = list[0] == "stuben";
                let classes = if package_zero {
                    palette.remove(0);
                    raw
                } else {
                    raw.into_iter().map(|v| v + 1).collect()
                };
                map = Some(SnowMap::new(
                    base,
                    4.,
                    (nx - 3) / 2 + 1,
                    (ny - 3) / 2 + 1,
                    classes,
                    palette,
                ));
            } else if name == "obstacles.bin" {
                objects = Some(
                    features::obstacles(&raw, grid, schema).map_err(|e| format!("{name} {e}"))?,
                )
            } else if name == "relief.bin" {
                features = Some(features::relief(&raw, grid).map_err(|e| format!("{name} {e}"))?)
            }
        }
        Ok(Self {
            schema,
            package_zero,
            global_slope: Default::default(),
            hash: hash.into(),
            origin,
            grid,
            surface: field.unwrap(),
            cover: depth.unwrap(),
            objects: objects.unwrap(),
            features: features.unwrap(),
            map: map.unwrap(),
        })
    }
}
