//! SHA-256 of `.pm7m` entries when hollowing and anti-aliasing are left off.
//!
//! Recorded after the empty-last-layer fix. `software_info.conf` is omitted because it carries
//! the version string. Test-only geometry and print settings; nothing here is a recommendation.

#![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]

use campanion_mesh::{Aabb, Mesh, Triangle, Vec3};
use campanion_resin::pm7m::{LayerParams, M7_MAX, ResinSettings};
use campanion_resin::supports::{SupportParams, generate_supports};
use campanion_resin::{Placement, build_pm7m};

fn settings(layer_height_mm: f64) -> ResinSettings {
    ResinSettings {
        layer_height_mm,
        bottom_layers: 2,
        bottom: LayerParams { exposure_s: 20.0, lift_height_mm: 4.0, lift_speed: 2.0 },
        normal: LayerParams { exposure_s: 2.5, lift_height_mm: 8.0, lift_speed: 6.0 },
        resin_name: "golden-test".into(),
    }
}

fn box_mesh(min: Vec3, max: Vec3) -> Mesh {
    Mesh::new(Aabb::from_corners(min, max).face_triangles().to_vec()).expect("box")
}

fn sphere(center: Vec3, radius: f64, stacks: usize, slices: usize) -> Mesh {
    let mut tris = Vec::new();
    for stack in 0..stacks {
        let v0 = std::f64::consts::PI * stack as f64 / stacks as f64;
        let v1 = std::f64::consts::PI * (stack + 1) as f64 / stacks as f64;
        for slice in 0..slices {
            let u0 = 2.0 * std::f64::consts::PI * slice as f64 / slices as f64;
            let u1 = 2.0 * std::f64::consts::PI * (slice + 1) as f64 / slices as f64;
            let p = |v: f64, u: f64| center.add(Vec3::new(radius * v.sin() * u.cos(), radius * v.sin() * u.sin(), radius * v.cos()));
            let (a, b, c, d) = (p(v0, u0), p(v1, u0), p(v1, u1), p(v0, u1));
            if stack != 0 {
                tris.push(Triangle { a, b: c, c: d });
            }
            if stack + 1 != stacks {
                tris.push(Triangle { a, b, c });
            }
        }
    }
    Mesh::new(tris).expect("sphere")
}

fn support_params() -> SupportParams {
    // Test-only. Not a print recommendation.
    SupportParams {
        raft_chamfer_angle_deg: 30.0,
        raft_thickness_mm: 1.5,
        raft_margin_mm: 2.0,
        raft_corner_relief_mm: 0.0,
        overhang_angle_deg: 45.0,
        support_spacing_mm: 6.0,
        tip_diameter_mm: 0.8,
        tip_length_mm: 1.0,
        pillar_diameter_mm: 1.2,
        foot_diameter_mm: 2.4,
        foot_height_mm: 0.6,
        part_lift_mm: 4.0,
    }
}

fn models() -> Vec<(&'static str, Mesh, Placement, f64)> {
    let box10 = box_mesh(Vec3::new(0.0, 0.0, 0.0), Vec3::new(10.0, 8.0, 2.0));
    let mut overlap = box10.triangles().to_vec();
    overlap.extend(box_mesh(Vec3::new(4.0, 0.0, 0.0), Vec3::new(14.0, 8.0, 2.0)).triangles());
    let mut sealed = box_mesh(Vec3::new(0.0, 0.0, 0.0), Vec3::new(12.0, 10.0, 4.0)).triangles().to_vec();
    let inner = Aabb::from_corners(Vec3::new(3.0, 3.0, 1.0), Vec3::new(8.0, 7.0, 3.0)).face_triangles();
    sealed.extend(inner.iter().map(|t| Triangle { a: t.a, b: t.c, c: t.b }));
    let mut island = box_mesh(Vec3::new(0.0, 0.0, 0.0), Vec3::new(10.0, 10.0, 1.0)).triangles().to_vec();
    island.extend(box_mesh(Vec3::new(2.0, 2.0, 4.0), Vec3::new(6.0, 6.0, 5.0)).triangles());
    let supported =
        generate_supports(&box_mesh(Vec3::new(0.0, 0.0, 0.0), Vec3::new(8.0, 6.0, 3.0)), &support_params(), &[], true).expect("supports").mesh;
    vec![
        ("box-center", box10, Placement::Center, 0.1),
        ("box-keep", box_mesh(Vec3::new(-4.0, -3.0, 0.0), Vec3::new(4.0, 3.0, 2.0)), Placement::Keep, 0.1),
        ("overlap", Mesh::new(overlap).unwrap(), Placement::Center, 0.1),
        ("sealed-void", Mesh::new(sealed).unwrap(), Placement::Center, 0.2),
        ("island", Mesh::new(island).unwrap(), Placement::Center, 0.25),
        ("sphere", sphere(Vec3::new(0.0, 0.0, 5.0), 5.0, 12, 24), Placement::Center, 0.5),
        ("supported", supported, Placement::Center, 0.5),
    ]
}

fn sha256(data: &[u8]) -> [u8; 32] {
    fn rotr(x: u32, n: u32) -> u32 {
        x.rotate_right(n)
    }
    const K: [u32; 64] = [
        0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1, 0x923f82a4, 0xab1c5ed5, 0xd807aa98, 0x12835b01, 0x243185be,
        0x550c7dc3, 0x72be5d74, 0x80deb1fe, 0x9bdc06a7, 0xc19bf174, 0xe49b69c1, 0xefbe4786, 0x0fc19dc6, 0x240ca1cc, 0x2de92c6f, 0x4a7484aa,
        0x5cb0a9dc, 0x76f988da, 0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7, 0xc6e00bf3, 0xd5a79147, 0x06ca6351, 0x14292967, 0x27b70a85,
        0x2e1b2138, 0x4d2c6dfc, 0x53380d13, 0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85, 0xa2bfe8a1, 0xa81a664b, 0xc24b8b70, 0xc76c51a3,
        0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070, 0x19a4c116, 0x1e376c08, 0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a, 0x5b9cca4f,
        0x682e6ff3, 0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208, 0x90befffa, 0xa4506ceb, 0xbef9a3f7, 0xc67178f2,
    ];
    let mut h: [u32; 8] = [0x6a09e667, 0xbb67ae85, 0x3c6ef372, 0xa54ff53a, 0x510e527f, 0x9b05688c, 0x1f83d9ab, 0x5be0cd19];
    let bit_len = (data.len() as u64).saturating_mul(8);
    let mut msg = data.to_vec();
    msg.push(0x80);
    while (msg.len() % 64) != 56 {
        msg.push(0);
    }
    msg.extend_from_slice(&bit_len.to_be_bytes());
    for chunk in msg.chunks(64) {
        let mut w = [0u32; 64];
        for (i, slot) in w.iter_mut().enumerate().take(16) {
            let j = i * 4;
            let Some(bytes) = chunk.get(j..j + 4) else {
                continue;
            };
            let Some(b0) = bytes.first().copied() else { continue };
            let Some(b1) = bytes.get(1).copied() else { continue };
            let Some(b2) = bytes.get(2).copied() else { continue };
            let Some(b3) = bytes.get(3).copied() else { continue };
            *slot = u32::from_be_bytes([b0, b1, b2, b3]);
        }
        for i in 16..64 {
            let s0 = rotr(w[i - 15], 7) ^ rotr(w[i - 15], 18) ^ (w[i - 15] >> 3);
            let s1 = rotr(w[i - 2], 17) ^ rotr(w[i - 2], 19) ^ (w[i - 2] >> 10);
            w[i] = w[i - 16].wrapping_add(s0).wrapping_add(w[i - 7]).wrapping_add(s1);
        }
        let mut a = h[0];
        let mut b = h[1];
        let mut c = h[2];
        let mut d = h[3];
        let mut e = h[4];
        let mut f = h[5];
        let mut g = h[6];
        let mut hh = h[7];
        for i in 0..64 {
            let s1 = rotr(e, 6) ^ rotr(e, 11) ^ rotr(e, 25);
            let ch = (e & f) ^ (!e & g);
            let t1 = hh.wrapping_add(s1).wrapping_add(ch).wrapping_add(K[i]).wrapping_add(w[i]);
            let s0 = rotr(a, 2) ^ rotr(a, 13) ^ rotr(a, 22);
            let maj = (a & b) ^ (a & c) ^ (b & c);
            let t2 = s0.wrapping_add(maj);
            hh = g;
            g = f;
            f = e;
            e = d.wrapping_add(t1);
            d = c;
            c = b;
            b = a;
            a = t1.wrapping_add(t2);
        }
        h[0] = h[0].wrapping_add(a);
        h[1] = h[1].wrapping_add(b);
        h[2] = h[2].wrapping_add(c);
        h[3] = h[3].wrapping_add(d);
        h[4] = h[4].wrapping_add(e);
        h[5] = h[5].wrapping_add(f);
        h[6] = h[6].wrapping_add(g);
        h[7] = h[7].wrapping_add(hh);
    }
    let mut out = [0u8; 32];
    for (i, word) in h.iter().enumerate() {
        out[i * 4..i * 4 + 4].copy_from_slice(&word.to_be_bytes());
    }
    out
}

fn hex(bytes: &[u8]) -> String {
    const HEX: &[u8; 16] = b"0123456789abcdef";
    let mut s = String::with_capacity(bytes.len() * 2);
    for &b in bytes {
        s.push(HEX[(b >> 4) as usize] as char);
        s.push(HEX[(b & 0xf) as usize] as char);
    }
    s
}

fn entry_lines(label: &str, bytes: &[u8]) -> Vec<String> {
    let entries = campanion_resin::zip::read_zip(bytes).expect("zip");
    entries.iter().filter(|e| e.name != "software_info.conf").map(|e| format!("{label} {} {}", e.name, hex(&sha256(&e.data)))).collect()
}

#[test]
fn sha256_abc() {
    assert_eq!(hex(&sha256(b"abc")), "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad");
}

#[test]
fn omitted_flags_match_recorded_entry_hashes() {
    let mut lines = Vec::new();
    for (label, mesh, placement, h) in models() {
        let (bytes, _) = build_pm7m(&mesh, &M7_MAX, &settings(h), placement).unwrap_or_else(|err| panic!("{label}: {err}"));
        lines.extend(entry_lines(label, &bytes));
    }
    let got = lines.join("\n");
    if std::env::var_os("CAMPANION_DUMP_GOLDEN").is_some() {
        panic!("GOLDEN\n{got}");
    }
    let expected = include_str!("golden_pm7m.sha256");
    assert_eq!(got.trim(), expected.trim(), "omitted flags changed a .pm7m entry");
}
