// Brief 6c, physics draft 2026-12-17, from 98676e2 and HANDOFF 1866b57.
use crate::{abi::*, *};
use serde_json::{Value, json};
use sha2::{Digest, Sha256};
use std::{
    fs,
    path::PathBuf,
    ptr::{null, null_mut},
    sync::atomic::{AtomicU64, Ordering},
};
const S: &str = "surface.ctl.f64";
const D: &str = "cover.ctl.f32";
const O: &str = "obstacles.bin";
const M: &str = "snowclass.u8";
struct Fixture {
    dir: PathBuf,
    meta: Value,
}
impl Drop for Fixture {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.dir);
    }
}
fn floats(a: &[f64]) -> Vec<u8> {
    a.iter().flat_map(|x| x.to_le_bytes()).collect()
}
fn record(id: u64, x: f64, y: f64) -> Vec<u8> {
    let mut b = Vec::new();
    for q in [1u32, 1, 0, 0] {
        b.extend(q.to_le_bytes())
    }
    b.extend(floats(&[x, y, 1., x, y, 7., 0., 0.5, 1.]));
    b.extend(id.to_le_bytes());
    b.extend(2u32.to_le_bytes());
    b.extend(0u32.to_le_bytes());
    b
}
fn heights() -> Vec<f64> {
    (0..133 * 67)
        .map(|k| 3000. + ((k * 7) % 21) as f64 * 0.01)
        .collect()
}
impl Fixture {
    fn new() -> Self {
        static ID: AtomicU64 = AtomicU64::new(0);
        let dir = std::env::temp_dir().join(format!(
            "edge-world-{}-{}",
            std::process::id(),
            ID.fetch_add(1, Ordering::Relaxed)
        ));
        fs::create_dir(&dir).unwrap();
        let mut f = Self {
            dir,
            meta: json!({"schema":"edge.cottonwood/2","files":{}}),
        };
        for (name, spacing, dims, origin, data) in [
            (S, 2, [133, 67], [-2, -2], floats(&heights())),
            (
                D,
                2,
                [133, 67],
                [-2, -2],
                1f32.to_le_bytes().repeat(133 * 67),
            ),
            (M, 4, [66, 33], [0, 0], vec![0; 66 * 33]),
            (
                O,
                256,
                [2, 1],
                [0, 0],
                [
                    [0u32, 2, 3].iter().flat_map(|q| q.to_le_bytes()).collect(),
                    record(90, 12., 4.),
                    record(110, 255.8, 32.),
                    record(20, 256.3, 32.),
                ]
                .concat(),
            ),
            (
                "relief.bin",
                256,
                [2, 1],
                [0, 0],
                [
                    [0u32, 1, 1, 2, 45]
                        .iter()
                        .flat_map(|q| q.to_le_bytes())
                        .collect(),
                    floats(&[16., 2., 19., 6., 0.2, 0.02, 0.]),
                ]
                .concat(),
            ),
        ] {
            f.meta["files"][name] = json!({"origin":origin,"dimensions":dims,"spacing":spacing,"format":name.rsplit('.').next().unwrap()});
            f.put(name, &data)
        }
        f.meta["files"][M]["palette"] = json!(["groomed"]);
        f.meta["files"][O]["materials"] =
            json!({"1":"rock","2":"wood","3":"steel","4":"polyethylene","5":"painted wood"});
        f.meta["files"][O]["record_bytes"] = json!(104);
        f.save();
        f
    }
    fn put(&mut self, name: &str, b: &[u8]) {
        fs::write(self.dir.join(name), b).unwrap();
        let spec = &mut self.meta["files"][name];
        spec["bytes"] = json!(b.len());
        spec["sha256"] = json!(format!("{:x}", Sha256::digest(b)));
        spec["crc32"] = json!(format!("{:08x}", crc32fast::hash(b)));
    }
    fn save(&mut self) {
        let mut data = self.meta.clone();
        data["content_sha256"] = json!(format!(
            "{:x}",
            Sha256::digest(serde_json::to_vec(&self.meta).unwrap())
        ));
        fs::write(self.dir.join("manifest.json"), data.to_string()).unwrap()
    }
    fn bad(mut self, name: &str, pos: usize, value: &[u8], reason: &str) {
        let mut b = fs::read(self.dir.join(name)).unwrap();
        b[pos..pos + value.len()].copy_from_slice(value);
        self.put(name, &b);
        self.save();
        self.reject(name, reason)
    }
    fn reject(&self, name: &str, reason: &str) {
        let e = World::open(&self.dir)
            .err()
            .expect("accepted invalid package");
        assert!(e.contains(name) && e.contains(reason), "{e}")
    }
    fn open(&self) -> u64 {
        let s = self.dir.to_str().unwrap();
        let mut h = 0;
        assert_eq!(unsafe { edge_world_open(s.as_ptr(), s.len(), &mut h) }, 0);
        h
    }
}
#[test]
fn dimensions() {
    let mut f = Fixture::new();
    f.meta["files"][S]["dimensions"][1] = json!(64);
    f.save();
    assert!(World::open(&f.dir).err().unwrap().contains("dimensions"))
}
#[test]
fn nan() {
    Fixture::new().bad(S, 0, &f64::NAN.to_le_bytes(), "non-finite")
}
#[test]
fn infinity() {
    Fixture::new().bad(D, 0, &f32::INFINITY.to_le_bytes(), "non-finite")
}
#[test]
fn negative_depth() {
    Fixture::new().bad(D, 0, &(-1f32).to_le_bytes(), "negative")
}
#[test]
fn nan_pose() {
    Fixture::new().bad(O, 28, &f64::NAN.to_le_bytes(), "non-finite")
}
#[test]
fn zero_size() {
    Fixture::new().bad(O, 28 + 7 * 8, &0f64.to_le_bytes(), "size")
}
#[test]
fn material() {
    Fixture::new().bad(O, 12 + 96, &142u32.to_le_bytes(), "material")
}
#[test]
fn palette() {
    Fixture::new().bad(M, 5, &[1], "palette")
}
#[test]
fn bad_schema() {
    let mut f = Fixture::new();
    f.meta["schema"] = json!("bad");
    f.save();
    f.reject("manifest", "schema")
}
#[test]
fn package_hash() {
    let f = Fixture::new();
    let p = f.dir.join("manifest.json");
    let mut m: Value = serde_json::from_slice(&fs::read(&p).unwrap()).unwrap();
    m["seed"] = json!(4);
    fs::write(&p, m.to_string()).unwrap();
    f.reject("manifest", "hash")
}
#[test]
fn file_hash() {
    let mut f = Fixture::new();
    f.meta["files"][S]["sha256"] = json!("bad");
    f.save();
    f.reject(S, "SHA")
}
#[test]
fn crc() {
    let mut f = Fixture::new();
    f.meta["files"][O]["crc32"] = json!("bad");
    f.save();
    f.reject(O, "CRC")
}
#[test]
fn size() {
    let f = Fixture::new();
    fs::write(f.dir.join(M), [0]).unwrap();
    f.reject(M, "size")
}
#[test]
fn bad_prefix() {
    Fixture::new().bad(O, 4, &9u32.to_le_bytes(), "offsets")
}
#[test]
fn duplicate_id() {
    Fixture::new().bad(O, 12 + 104 + 88, &90u64.to_le_bytes(), "duplicate")
}
#[test]
fn v1() {
    let mut f = Fixture::new();
    f.meta["schema"] = json!("edge.cottonwood/1");
    let raw = fs::read(f.dir.join(O)).unwrap();
    let mut b = raw[..12].to_vec();
    for r in raw[12..].as_chunks::<104>().0 {
        b.extend(&r[..88])
    }
    f.put(O, &b);
    let old = f.meta["files"].as_object_mut().unwrap().remove(D).unwrap();
    f.meta["files"]["cover.ctl.f64"] = old;
    f.meta["files"]["cover.ctl.f64"]["format"] = json!("f64");
    f.put("cover.ctl.f64", &1f64.to_le_bytes().repeat(133 * 67));
    f.save();
    assert_eq!(World::open(&f.dir).unwrap().schema, 1)
}
#[test]
fn matches_core() {
    let f = Fixture::new();
    let h = f.open();
    let q = HeightField::new(133, 67, 2., heights());
    let xy = [
        -10., 20., 0., 0., 1.07, 3.23, 256.49, 3.4, 260., 128., 410., 150.,
    ];
    let mut a = [0.; 18];
    let mut d = [0.; 6];
    let mut c = [9; 6];
    unsafe {
        assert_eq!(
            edge_world_sample_surface(h, xy.as_ptr(), 6, a.as_mut_ptr()),
            0
        );
        assert_eq!(
            edge_world_sample_cover(h, xy.as_ptr(), 6, d.as_mut_ptr()),
            0
        );
        assert_eq!(edge_world_snow_class(h, xy.as_ptr(), 6, c.as_mut_ptr()), 0);
    }
    for (i, p) in xy.as_chunks::<2>().0.iter().enumerate() {
        let (z, x, y) = q.height_gradient(p[0] + 2., p[1] + 2.);
        for (j, w) in [z, x, y].iter().enumerate() {
            assert_eq!(w.to_bits(), a[i * 3 + j].to_bits())
        }
        assert!((d[i] - 1.).abs() < 1e-12);
        assert_eq!(c[i], 0);
    }
    edge_world_close(h);
}
#[test]
fn two_loads_brute_force() {
    let f = Fixture::new();
    let w = World::open(&f.dir).unwrap();
    let w2 = World::open(&f.dir).unwrap();
    for (p, r) in [
        ([256., 32.], 0.),
        ([252., 32.], 4.),
        ([0., 0.], 600.),
        ([12., 5.], 0.5),
        ([25., 32.], 1.),
    ] {
        let wanted: Vec<u64> = [(12., 4., 90), (255.8, 32., 110), (256.3, 32., 20)]
            .into_iter()
            .filter(|(x, y, _)| libm::hypot(p[0] - x, p[1] - y) <= r + 0.5)
            .map(|t| t.2)
            .collect();
        for a in [&w, &w2] {
            let b = a.try_region(p, r, Snowpack::hard_piste()).unwrap();
            assert_eq!(b.obstacle_ids, wanted);
            assert_eq!(b.snow.obstacles.list.len(), wanted.len());
        }
    }
}
#[test]
fn invalid_calls() {
    let f = Fixture::new();
    let h = f.open();
    let mut count = 0;
    let mut buf = [0u8; 9];
    let mut info = EdgeWorldInfo::default();
    unsafe {
        assert_eq!(edge_world_abi_version(), 1);
        assert_eq!(edge_world_open(null(), 0, null_mut()), 1);
        assert_eq!(edge_world_info(h, null_mut()), 1);
        assert_eq!(edge_world_sample_surface(h, null(), 1, null_mut()), 1);
        assert_eq!(edge_world_sample_surface(h, null(), 0, null_mut()), 0);
        assert_eq!(
            edge_world_obstacles_near(h, 256., 32., 1., null_mut(), 0, &mut count),
            3
        );
        assert_eq!(count, 2);
        assert!(edge_world_last_error(h, buf.as_mut_ptr(), buf.len()) > 8);
        assert_eq!(buf[8], 0);
        assert_eq!(
            edge_world_relief_near(h, 16., 2., 1., null_mut(), 0, &mut count),
            3
        );
        assert_eq!(count, 1);
        assert_eq!(edge_world_close(h), 0);
        assert_eq!(edge_world_close(h), 0);
        assert_eq!(edge_world_close(0), 0);
        assert_eq!(edge_world_info(h, &mut info), 2);
    }
}
#[test]
#[ignore = "real package via EDGE_WORLD_PACKAGE"]
fn real_million() {
    let start = std::time::Instant::now();
    let w = World::open(std::env::var("EDGE_WORLD_PACKAGE").unwrap()).unwrap();
    eprintln!(
        "open {:?}, {} obstacles, {} relief",
        start.elapsed(),
        w.objects.count,
        w.features.count
    );
    let sum: f64 = (0..1_000_000)
        .map(|i| {
            w.sample(
                (i % 1000) as f64 * 10. - 5000.,
                (i / 1000) as f64 * 10. - 6200.,
            )
            .0
        })
        .sum();
    assert!(sum.is_finite());
    for at in [[304., -156.], [-196., -3482.], [624., 682.]] {
        let r = w.try_region(at, 60., palette::stuben()).unwrap();
        assert_eq!(r.obstacle_ids.len(), r.snow.obstacles.list.len());
        assert!(r.plan_slope <= std::f64::consts::FRAC_PI_3);
        eprintln!(
            "region {at:?}: {} objects, {} deg",
            r.obstacle_ids.len(),
            r.plan_slope.to_degrees()
        );
    }
}
#[test]
fn readers_share_handle() {
    let f = Fixture::new();
    let h = f.open();
    std::thread::scope(|s| {
        for k in 0..8 {
            s.spawn(move || {
                let xy = [250.0 + k as f64, 42.0];
                let mut first = [0.; 3];
                let mut now = [0.; 3];
                let mut rows = [EdgeObstacle::default(); 2];
                let mut count = 0;
                unsafe {
                    assert_eq!(
                        edge_world_sample_surface(h, xy.as_ptr(), 1, first.as_mut_ptr()),
                        0
                    );
                    for _ in 0..100 {
                        assert_eq!(
                            edge_world_sample_surface(h, xy.as_ptr(), 1, now.as_mut_ptr()),
                            0
                        );
                        assert_eq!(now.map(f64::to_bits), first.map(f64::to_bits));
                        assert_eq!(
                            edge_world_obstacles_near(
                                h,
                                256.,
                                32.,
                                1.,
                                rows.as_mut_ptr(),
                                2,
                                &mut count
                            ),
                            0
                        );
                        assert_eq!((count, rows[0].id, rows[1].id), (2, 110, 20));
                    }
                }
            });
        }
    });
    assert_eq!(edge_world_close(h), 0);
}
#[test]
fn rotated_lip_crosses_tile() {
    let mut f = Fixture::new();
    let mut raw = fs::read(f.dir.join(O)).unwrap();
    let base = 12 + 104;
    raw[base..base + 4].copy_from_slice(&2u32.to_le_bytes());
    raw[base + 4..base + 8].copy_from_slice(&8u32.to_le_bytes());
    raw[base + 16..base + 88].copy_from_slice(&floats(&[
        254.,
        32.,
        3.,
        1.,
        6.,
        3.,
        std::f64::consts::FRAC_PI_2,
        0.25,
        0.,
    ]));
    raw[base + 96..base + 100].copy_from_slice(&1u32.to_le_bytes());
    f.put(O, &raw);
    f.save();
    let world = World::open(&f.dir).unwrap();
    for i in 0..80 {
        let x = 257. + 0.05 * i as f64;
        let n = world
            .try_region([x, 32.], 0.125, Snowpack::groomed())
            .unwrap()
            .snow
            .obstacles
            .list
            .len();
        assert_eq!(n, usize::from(x <= 260.125));
    }
}
#[test]
fn corduroy_is_visual_and_post_keeps_id() {
    let mut f = Fixture::new();
    let mut raw = fs::read(f.dir.join(O)).unwrap();
    raw[12..16].copy_from_slice(&6u32.to_le_bytes());
    raw[12 + 96..12 + 100].copy_from_slice(&5u32.to_le_bytes());
    f.put(O, &raw);
    let ridge = [
        [0u32, 1, 1, 1, 1]
            .iter()
            .flat_map(|q| q.to_le_bytes())
            .collect(),
        floats(&[2., 0., 0., 0., 0.1, 0.01, 0.]),
    ]
    .concat();
    f.put("relief.bin", &ridge);
    f.save();
    let w = World::open(&f.dir).unwrap();
    assert!(w.try_region([2., 0.], 0.5, Snowpack::groomed()).is_ok());
    let r = w.try_region([2., 0.], 15., Snowpack::groomed()).unwrap();
    assert!(matches!(r.snow.relief, Relief::None));
    assert_eq!(r.obstacle_ids, vec![90]);
    assert!(matches!(
        r.snow.obstacles.list[0].shape,
        edge_core::obstacle::Shape::Capsule { .. }
    ));
}
#[test]
fn tracks_and_class_zero() {
    let mut f = Fixture::new();
    f.meta["files"][M]["palette"] = json!(["stuben", "new_snow_10", "hard_piste"]);
    let mut grid = vec![0; 66 * 33];
    grid[1] = 1;
    grid[2] = 2;
    f.put(M, &grid);
    f.save();
    let w = World::open(&f.dir).unwrap();
    let r = w.try_region([16., 2.], 1., Snowpack::groomed()).unwrap();
    assert!(!matches!(r.snow.relief, Relief::None));
    assert_eq!(r.snow.pack_of(0).name, "Stuben");
    assert_eq!(r.snow.pack_of(1).name, Snowpack::new_snow_10().name);
    assert_eq!(r.snow.pack_of(2).name, Snowpack::hard_piste().name);
    let mut classes = [9; 3];
    let xy = [0., 0., 4., 0., 8., 0.];
    let h = f.open();
    unsafe {
        assert_eq!(
            edge_world_snow_class(h, xy.as_ptr(), 3, classes.as_mut_ptr()),
            0
        );
    }
    assert_eq!(classes, [0, 1, 2]);
    edge_world_close(h);
}
#[test]
fn covered_slope_is_local_and_capped() {
    let mut f = Fixture::new();
    let mut depth = vec![];
    let mut z = vec![];
    for k in 0..133 * 67 {
        let x = (k % 133) as f64 * 2. - 2.;
        let rise = |a: f64| libm::tan(a.to_radians());
        z.push(
            x.min(80.) * rise(75.)
                + (x - 80.).clamp(0., 80.) * rise(30.)
                + (x - 160.).max(0.) * rise(70.),
        );
        depth.extend(if x < 86. { 0f32 } else { 1f32 }.to_le_bytes());
    }
    f.put(S, &floats(&z));
    f.put(D, &depth);
    f.save();
    let w = World::open(&f.dir).unwrap();
    // The runtime shares a single 45 degree bound even over a bare start.
    assert_eq!(w.package_slope(), std::f64::consts::FRAC_PI_4);
    for (x, r, deg) in [(74., 30., 30.), (204., 15., 60.), (48., 5., 0.)] {
        let fixed = w.persistent_region([x, 32.], r, palette::stuben()).unwrap();
        assert_eq!(fixed.plan_slope, w.package_slope());
        let q = w.try_region([x, 32.], r, palette::stuben()).unwrap();
        assert!(
            (q.plan_slope.to_degrees() - deg).abs() < 1e-7,
            "{}",
            q.plan_slope
        );
        assert_eq!(q.snow.columns.cell(), q.snow.pack.plan_cell(q.plan_slope));
    }
}
#[test]
fn authored_rib_vertex_bounds() {
    // LE record 451137, direct survey 5e94430e. Measured in the independent
    // C++ CottonCrag::Rib vertex sink (216 vertices in centimetres).
    let hex=b"02000000000000001fbc76a2000000000000c8aaa93e72400000805bf84563c01adc65e4215bab404e14ea97fcd8f23f666666e0843d07406ae651adcba60a400f8372bd0feadebfec51b81e85ebd13f000000000000000085cd3df518e6f7ac0100000000000000";
    let mut raw = vec![0, 0, 0, 0, 1, 0, 0, 0];
    raw.extend(
        hex.as_chunks::<2>()
            .0
            .iter()
            .map(|s| u8::from_str_radix(std::str::from_utf8(s).unwrap(), 16).unwrap()),
    );
    let g = Grid {
        origin: [256., -256.],
        nx: 129,
        ny: 129,
        step: 2.,
        tiles: [1, 1],
    };
    let rec = features::obstacles(&raw, g, 2).unwrap().bins[0][0];
    assert_eq!(rec.id, 12463683488639208837);
    for material in [1, 5] {
        let edge = EdgeObstacle { material, ..rec };
        let edge_core::obstacle::Shape::RoundedBox { c, half, r, .. } =
            edge.obstacle().unwrap().shape
        else {
            panic!("expected box")
        };
        assert!((c.z - half.z - r - 3498.234752492004).abs() < 0.01);
        assert!((c.z + half.z + r - 3504.897638833218).abs() < 0.01);
    }
}
