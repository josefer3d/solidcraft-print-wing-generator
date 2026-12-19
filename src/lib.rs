//! PRINT WING GENERATOR — Native SolidCraft WebAssembly Component Plugin (craft:plugin@0.2.0).

use serde::Deserialize;
use serde_json::{json, Value};

wit_bindgen::generate!({
    world: "command-plugin",
    path: "wit",
});

use craft::plugin::commands;
use craft::plugin::types::{CommandFailure, FieldFailure, PluginError};
use exports::craft::plugin::entry::Guest;

type Pt = (f64, f64);

#[derive(Debug, Deserialize)]
#[serde(default)]
struct WingInput {
    print_mode: String,
    wall_thickness_mm: f64,
    rib_wall_mm: f64,
    root_naca: String,
    tip_naca: String,
    span_mm: f64,
    root_chord_mm: f64,
    tip_chord_mm: f64,
    sweep_x_mm: f64,
    dihedral_y_mm: f64,
    twist_deg: f64,
    rib_thickness_mm: f64,
    center_gap_mm: f64,
    rib_angle_deg: f64,
    rib_spacing_mm: f64,
    tunnel_slots: bool,
    lightening_holes: i64,
    spar_dia_mm: f64,
    spar_chord_pct: f64,
    enable_servo: bool,
    wire_dia_mm: f64,
    servo_bay_depth_mm: f64,
    enable_aileron: bool,
    aileron_chord_pct: f64,
    joiner_lip_mm: f64,
}

impl Default for WingInput {
    fn default() -> Self {
        Self {
            print_mode: "vase".into(),
            wall_thickness_mm: 0.45,
            rib_wall_mm: 0.45,
            root_naca: "2412".into(),
            tip_naca: String::new(),
            span_mm: 200.0,
            root_chord_mm: 180.0,
            tip_chord_mm: 180.0,
            sweep_x_mm: 0.0,
            dihedral_y_mm: 0.0,
            twist_deg: 0.0,
            rib_thickness_mm: 0.08,
            center_gap_mm: 1.00,
            rib_angle_deg: 45.0,
            rib_spacing_mm: 35.0,
            tunnel_slots: true,
            lightening_holes: 5,
            spar_dia_mm: 6.2,
            spar_chord_pct: 30.0,
            enable_servo: true,
            wire_dia_mm: 4.5,
            servo_bay_depth_mm: 12.5,
            enable_aileron: false,
            aileron_chord_pct: 22.0,
            joiner_lip_mm: 0.0,
        }
    }
}

fn r4(v: f64) -> f64 {
    (v * 10000.0).round() / 10000.0
}

fn run_cmd(cmd: &str, args: Value) -> Result<String, PluginError> {
    commands::run(cmd, &args.to_string()).map_err(|e| match e {
        PluginError::CommandFailed(cf) => PluginError::CommandFailed(cf),
        other => other,
    })
}

fn signed_area(pts: &[Pt]) -> f64 {
    let n = pts.len();
    if n < 3 {
        return 0.0;
    }
    let mut a = 0.0;
    for i in 0..n {
        let (x1, y1) = pts[i];
        let (x2, y2) = pts[(i + 1) % n];
        a += x1 * y2 - x2 * y1;
    }
    0.5 * a
}

fn generate_naca4(code: &str, num_half: usize) -> Result<Vec<Pt>, PluginError> {
    let digits: String = code.chars().filter(|c| c.is_ascii_digit()).collect();
    if digits.len() != 4 {
        return Err(PluginError::InvalidInput(FieldFailure {
            field: "root_naca".into(),
            reason: format!("NACA code must be 4 digits (e.g. '2412'), got '{code}'"),
        }));
    }
    let bytes = digits.as_bytes();
    let m = (bytes[0] - b'0') as f64 / 100.0;
    let p = (bytes[1] - b'0') as f64 / 10.0;
    let t = (((bytes[2] - b'0') * 10 + (bytes[3] - b'0')) as f64) / 100.0;
    if t <= 0.0 {
        return Err(PluginError::InvalidInput(FieldFailure {
            field: "root_naca".into(),
            reason: "NACA thickness must be > 0".into(),
        }));
    }

    let mut upper = Vec::with_capacity(num_half + 1);
    let mut lower = Vec::with_capacity(num_half + 1);
    for i in 0..=num_half {
        let beta = std::f64::consts::PI * (i as f64) / (num_half as f64);
        let x = 0.5 * (1.0 - beta.cos());
        let yt = 5.0
            * t
            * (0.2969 * x.sqrt() - 0.1260 * x - 0.3516 * x * x + 0.2843 * x.powi(3)
                - 0.1036 * x.powi(4));
        let (yc, theta) = if m > 0.0 && p > 0.0 && p < 1.0 {
            if x < p {
                let yc = (m / (p * p)) * (2.0 * p * x - x * x);
                let dyc = (2.0 * m / (p * p)) * (p - x);
                (yc, dyc.atan())
            } else {
                let yc = (m / ((1.0 - p).powi(2))) * ((1.0 - 2.0 * p) + 2.0 * p * x - x * x);
                let dyc = (2.0 * m / ((1.0 - p).powi(2))) * (p - x);
                (yc, dyc.atan())
            }
        } else {
            (0.0, 0.0)
        };
        upper.push((x - yt * theta.sin(), yc + yt * theta.cos()));
        lower.push((x + yt * theta.sin(), yc - yt * theta.cos()));
    }

    upper.reverse();
    let mut selig = upper;
    selig.extend_from_slice(&lower[1..lower.len() - 1]);
    if signed_area(&selig) < 0.0 {
        selig.reverse();
    }
    Ok(resample_profile(&selig, 64))
}

fn resample_profile(pts: &[Pt], count: usize) -> Vec<Pt> {
    let n = pts.len();
    let mut cum = Vec::with_capacity(n + 1);
    cum.push(0.0);
    for i in 0..n {
        let (x1, y1) = pts[i];
        let (x2, y2) = pts[(i + 1) % n];
        cum.push(cum[i] + (x2 - x1).hypot(y2 - y1));
    }
    let total = *cum.last().unwrap_or(&1.0);
    let mut out = Vec::with_capacity(count);
    let mut seg = 0usize;
    for k in 0..count {
        let target = total * (k as f64) / (count as f64);
        while seg + 1 < n && cum[seg + 1] < target {
            seg += 1;
        }
        let seg_len = cum[seg + 1] - cum[seg];
        let t = if seg_len <= 1e-12 {
            0.0
        } else {
            (target - cum[seg]) / seg_len
        };
        let (x1, y1) = pts[seg];
        let (x2, y2) = pts[(seg + 1) % n];
        out.push((x1 + t * (x2 - x1), y1 + t * (y2 - y1)));
    }
    out
}

fn transform_2d(pts: &[Pt], chord: f64, ox: f64, oy: f64, twist_deg: f64) -> Vec<Pt> {
    let rad = twist_deg.to_radians();
    let (c, s) = (rad.cos(), rad.sin());
    let pivot = 0.25 * chord;
    pts.iter()
        .map(|&(nx, ny)| {
            let x = nx * chord - pivot;
            let y = ny * chord;
            (x * c - y * s + pivot + ox, x * s + y * c + oy)
        })
        .collect()
}

fn local_upper_lower(pts: &[Pt], x_val: f64) -> (f64, f64) {
    let n = pts.len();
    let mut ys = Vec::new();
    for i in 0..n {
        let (x1, y1) = pts[i];
        let (x2, y2) = pts[(i + 1) % n];
        if (x1 <= x_val && x_val <= x2) || (x2 <= x_val && x_val <= x1) {
            if (x2 - x1).abs() > 1e-7 {
                let t = (x_val - x1) / (x2 - x1);
                ys.push(y1 + t * (y2 - y1));
            }
        }
    }
    if ys.len() < 2 {
        return (0.0, 0.0);
    }
    let max_y = ys.iter().cloned().fold(f64::NEG_INFINITY, f64::max);
    let min_y = ys.iter().cloned().fold(f64::INFINITY, f64::min);
    (max_y, min_y)
}

fn offset_inward(pts: &[Pt], offset: f64) -> Vec<Pt> {
    if offset <= 0.0 {
        return pts.to_vec();
    }
    let n = pts.len();
    let mut out = Vec::with_capacity(n);
    for i in 0..n {
        let p0 = pts[(i + n - 1) % n];
        let p1 = pts[i];
        let p2 = pts[(i + 1) % n];
        let (e1x, e1y) = (p1.0 - p0.0, p1.1 - p0.1);
        let (e2x, e2y) = (p2.0 - p1.0, p2.1 - p1.1);
        let l1 = e1x.hypot(e1y);
        let l2 = e2x.hypot(e2y);
        if l1 < 1e-9 || l2 < 1e-9 {
            continue;
        }
        let (n1x, n1y) = (-e1y / l1, e1x / l1);
        let (n2x, n2y) = (-e2y / l2, e2x / l2);
        let (bx, by) = (n1x + n2x, n1y + n2y);
        let bl = bx.hypot(by);
        let (nx, ny, sc) = if bl < 1e-6 {
            (n1x, n1y, offset)
        } else {
            let (ux, uy) = (bx / bl, by / bl);
            let dot = ux * n1x + uy * n1y;
            let sc = if dot < 0.4 { offset * 2.5 } else { offset / dot };
            (ux, uy, sc)
        };
        out.push((p1.0 + nx * sc, p1.1 + ny * sc));
    }
    out
}

fn pts_val(pts: &[Pt]) -> Value {
    Value::Array(pts.iter().map(|&(x, y)| json!([r4(x), r4(y)])).collect())
}

fn add_profile_sketch(name: &str, pts: &[Pt], z_off: f64, spline: bool) -> Result<(), PluginError> {
    let mut sk = json!({"plane": "XY", "name": name});
    if z_off.abs() > 1e-4 {
        sk["offset"] = json!(r4(z_off));
    }
    run_cmd("sketch.create", sk)?;
    if spline {
        run_cmd(
            "sketch.spline.fit_point",
            json!({"points": pts_val(pts), "periodic": true}),
        )?;
    } else {
        run_cmd(
            "sketch.line",
            json!({"points": pts_val(pts), "closed": true, "infer": false}),
        )?;
    }
    run_cmd("sketch.finish", json!({}))?;
    Ok(())
}

#[allow(clippy::too_many_arguments)]
fn add_extrude_or_loft(
    prefix: &str,
    root_pts: &[Pt],
    tip_pts: Option<&[Pt]>,
    span: f64,
    op: &str,
    body_name: Option<&str>,
    targets: Option<&[&str]>,
    spline: bool,
    z_start: f64,
    touching: Option<&str>,
) -> Result<(), PluginError> {
    let rsk = format!("{prefix}_RootSk");
    add_profile_sketch(&rsk, root_pts, z_start, spline)?;
    if let Some(tpts) = tip_pts {
        let tsk = format!("{prefix}_TipSk");
        add_profile_sketch(&tsk, tpts, z_start + span, spline)?;
        let mut p = json!({
            "sections": [{"sketch": rsk}, {"sketch": tsk}],
            "operation": op,
            "name": prefix
        });
        if let Some(bn) = body_name {
            p["body_name"] = json!(bn);
        }
        if let Some(tg) = targets {
            p["targets"] = json!(tg);
        }
        if let Some(tc) = touching {
            p["touching"] = json!(tc);
        }
        run_cmd("solid.loft", p)?;
        run_cmd("browser.visibility", json!({"items": [rsk, tsk], "visible": false}))?;
    } else {
        let mut p = json!({
            "sketch": rsk,
            "distance": r4(span),
            "operation": op,
            "name": prefix
        });
        if let Some(bn) = body_name {
            p["body_name"] = json!(bn);
        }
        if let Some(tg) = targets {
            p["targets"] = json!(tg);
        }
        if let Some(tc) = touching {
            p["touching"] = json!(tc);
        }
        run_cmd("solid.extrude", p)?;
    }
    Ok(())
}

#[allow(clippy::too_many_arguments)]
fn add_circle_feature(
    prefix: &str,
    rx: f64,
    ry: f64,
    tx: Option<f64>,
    ty: Option<f64>,
    radius: f64,
    span: f64,
    op: &str,
    targets: &[&str],
    z_start: f64,
    touching: Option<&str>,
) -> Result<(), PluginError> {
    let rsk = format!("{prefix}_RootSk");
    let mut sk = json!({"plane": "XY", "name": rsk});
    if z_start.abs() > 1e-4 {
        sk["offset"] = json!(r4(z_start));
    }
    run_cmd("sketch.create", sk)?;
    run_cmd(
        "sketch.circle.center",
        json!({"center": [r4(rx), r4(ry)], "radius": r4(radius), "connect": false}),
    )?;
    run_cmd("sketch.finish", json!({}))?;

    if let (Some(txv), Some(tyv)) = (tx, ty) {
        if (txv - rx).abs() > 1e-4 || (tyv - ry).abs() > 1e-4 {
            let tsk = format!("{prefix}_TipSk");
            run_cmd(
                "sketch.create",
                json!({"plane": "XY", "offset": r4(z_start + span), "name": tsk}),
            )?;
            run_cmd(
                "sketch.circle.center",
                json!({"center": [r4(txv), r4(tyv)], "radius": r4(radius), "connect": false}),
            )?;
            run_cmd("sketch.finish", json!({}))?;
            let mut p = json!({
                "sections": [{"sketch": rsk}, {"sketch": tsk}],
                "operation": op,
                "targets": targets,
                "name": prefix
            });
            if let Some(tc) = touching {
                p["touching"] = json!(tc);
            }
            run_cmd("solid.loft", p)?;
            run_cmd("browser.visibility", json!({"items": [rsk, tsk], "visible": false}))?;
            return Ok(());
        }
    }
    let mut p = json!({
        "sketch": rsk,
        "distance": r4(span),
        "operation": op,
        "targets": targets,
        "name": prefix
    });
    if let Some(tc) = touching {
        p["touching"] = json!(tc);
    }
    run_cmd("solid.extrude", p)?;
    Ok(())
}

fn clip_seg(
    x1: f64,
    y1: f64,
    x2: f64,
    y2: f64,
    rx1: f64,
    ry1: f64,
    rx2: f64,
    ry2: f64,
) -> Option<(f64, f64, f64, f64)> {
    let (dx, dy) = (x2 - x1, y2 - y1);
    let (mut t0, mut t1) = (0.0f64, 1.0f64);
    for (p, q) in [(-dx, x1 - rx1), (dx, rx2 - x1), (-dy, y1 - ry1), (dy, ry2 - y1)] {
        if p.abs() < 1e-12 {
            if q < 0.0 {
                return None;
            }
        } else {
            let r = q / p;
            if p < 0.0 {
                if r > t1 {
                    return None;
                }
                if r > t0 {
                    t0 = r;
                }
            } else {
                if r < t0 {
                    return None;
                }
                if r < t1 {
                    t1 = r;
                }
            }
        }
    }
    let (nx1, ny1, nx2, ny2) = (x1 + t0 * dx, y1 + t0 * dy, x1 + t1 * dx, y1 + t1 * dy);
    if (nx2 - nx1).hypot(ny2 - ny1) < 1.0 {
        None
    } else {
        Some((nx1, ny1, nx2, ny2))
    }
}

fn station_xy(pts: &[Pt], pct: f64) -> (f64, f64) {
    let xl = pts.iter().map(|p| p.0).fold(f64::INFINITY, f64::min);
    let xh = pts.iter().map(|p| p.0).fold(f64::NEG_INFINITY, f64::max);
    let sx = xl + (xh - xl).max(1.0) * (pct / 100.0);
    let (yu, yl) = local_upper_lower(pts, sx);
    (sx, 0.5 * (yu + yl))
}

fn build_wing(p: &WingInput) -> Result<Value, PluginError> {
    let root_norm = generate_naca4(&p.root_naca, 40)?;
    let has_tip_naca = !p.tip_naca.trim().is_empty();
    let tip_norm = if has_tip_naca {
        generate_naca4(&p.tip_naca, 40)?
    } else {
        root_norm.clone()
    };

    let root_outer = transform_2d(&root_norm, p.root_chord_mm, 0.0, 0.0, 0.0);
    let is_straight = !has_tip_naca
        && (p.tip_chord_mm - p.root_chord_mm).abs() < 1e-3
        && p.sweep_x_mm.abs() < 1e-3
        && p.dihedral_y_mm.abs() < 1e-3
        && p.twist_deg.abs() < 1e-3;
    let tip_outer = if is_straight {
        None
    } else {
        Some(transform_2d(
            &tip_norm,
            p.tip_chord_mm,
            p.sweep_x_mm,
            p.dihedral_y_mm,
            p.twist_deg,
        ))
    };

    let is_smooth = p.print_mode.eq_ignore_ascii_case("smooth_skin");
    let wall_mm = p.wall_thickness_mm.max(0.40);
    let wing_name = if is_smooth {
        "Wing_SmoothSkin"
    } else {
        "Wing_VaseMode"
    };

    // 1. Outer wing solid
    add_extrude_or_loft(
        "WingOuter",
        &root_outer,
        tip_outer.as_deref(),
        p.span_mm,
        "new",
        Some(wing_name),
        None,
        true,
        0.0,
        None,
    )?;

    // In Smooth Skin (Option A) mode, hollow out the outer wing cleanly so the exterior stays 100% smooth
    if is_smooth {
        let mut r_in = offset_inward(&root_outer, wall_mm);
        let mut t_in = tip_outer.as_ref().map(|t| offset_inward(t, wall_mm));
        if let Some(ref mut ti) = t_in {
            r_in = resample_profile(&r_in, 64);
            *ti = resample_profile(ti, 64);
        }
        let (cav_r, cav_t, cav_z0, cav_span) = if let Some(ref ti) = t_in {
            let n = r_in.len().min(ti.len());
            let t0 = -1.0 / p.span_mm.max(1.0);
            let t1 = 1.0 + 1.0 / p.span_mm.max(1.0);
            let re: Vec<Pt> = (0..n)
                .map(|i| (r_in[i].0 + t0 * (ti[i].0 - r_in[i].0), r_in[i].1 + t0 * (ti[i].1 - r_in[i].1)))
                .collect();
            let te: Vec<Pt> = (0..n)
                .map(|i| (r_in[i].0 + t1 * (ti[i].0 - r_in[i].0), r_in[i].1 + t1 * (ti[i].1 - r_in[i].1)))
                .collect();
            (re, Some(te), -1.0, p.span_mm + 2.0)
        } else {
            (r_in, None, -1.0, p.span_mm + 2.0)
        };
        add_extrude_or_loft(
            "SmoothCavity",
            &cav_r,
            cav_t.as_deref(),
            cav_span,
            "cut",
            None,
            Some(&[wing_name]),
            true,
            cav_z0,
            None,
        )?;
    }

    let mut min_x = f64::INFINITY;
    let mut max_x = f64::NEG_INFINITY;
    let mut min_y = f64::INFINITY;
    let mut max_y = f64::NEG_INFINITY;
    for &(x, y) in root_outer.iter().chain(tip_outer.iter().flatten()) {
        min_x = min_x.min(x);
        max_x = max_x.max(x);
        min_y = min_y.min(y);
        max_y = max_y.max(y);
    }
    let y_bot = min_y - 3.0;
    let y_top = max_y + 3.0;
    let y_total = (max_y - min_y) + 10.0;
    let ail_pct = if p.enable_aileron {
        p.aileron_chord_pct
    } else {
        0.0
    };
    let te_margin = if ail_pct > 1.0 {
        ail_pct / 100.0 + 0.03
    } else {
        0.05
    };

    // 2. Geodesic Ribs via native Thin Extrude (0.08 mm) with intact outer frame -> 1 single body "Ribs"
    run_cmd(
        "sketch.create",
        json!({"plane": "XZ", "name": "GeodesicGridSk"}),
    )?;
    let (fx1, fx2) = (min_x - 6.0, max_x + 6.0);
    let (fz1, fz2) = (-(p.span_mm + 6.0), 6.0);
    run_cmd(
        "sketch.rectangle.two_point",
        json!({"p0": [r4(fx1), r4(fz1)], "p1": [r4(fx2), r4(fz2)], "connect": false}),
    )?;

    let (cx, cz) = (0.5 * (fx1 + fx2), 0.5 * (fz1 + fz2));
    let half_diag = 0.5 * (fx2 - fx1).hypot(fz2 - fz1) + 5.0;
    let half_len = half_diag + 10.0;
    let step = p.rib_spacing_mm.max(5.0);
    let cnt = (half_diag / step).ceil() as i32;
    let angles: Vec<f64> = if p.rib_angle_deg.abs() <= 1e-3 {
        vec![0.0, 90.0]
    } else if (p.rib_angle_deg.abs() - 90.0).abs() <= 1e-3 {
        vec![90.0]
    } else {
        vec![p.rib_angle_deg, -p.rib_angle_deg]
    };
    for ang in angles {
        let rad = ang.to_radians();
        let (ux, uz) = (rad.cos(), rad.sin());
        let (vx, vz) = (-uz, ux);
        for k in -cnt..=cnt {
            let bx = cx + vx * (k as f64 * step);
            let bz = cz + vz * (k as f64 * step);
            if let Some((a, b, c, d)) = clip_seg(
                bx - ux * half_len,
                bz - uz * half_len,
                bx + ux * half_len,
                bz + uz * half_len,
                fx1,
                fz1,
                fx2,
                fz2,
            ) {
                run_cmd(
                    "sketch.line",
                    json!({"points": [[r4(a), r4(b)], [r4(c), r4(d)]], "connect": false, "infer": false}),
                )?;
            }
        }
    }
    run_cmd("sketch.finish", json!({}))?;
    let rib_t = if is_smooth {
        p.rib_wall_mm.max(0.40)
    } else {
        p.rib_thickness_mm.max(0.05)
    };
    run_cmd(
        "solid.extrude",
        json!({
            "sketch": "GeodesicGridSk",
            "thin": true,
            "thickness": r4(rib_t),
            "side": "center",
            "distance": r4(y_total),
            "direction": "symmetric",
            "operation": "new",
            "touching": "one_body",
            "body_name": "Ribs",
            "name": "RibsThinExtrude"
        }),
    )?;

    // LE & TE protection cuts inside [min_x-2, max_x+2] (keeps outer frame intact)
    let le_box = |pts: &[Pt]| -> Vec<Pt> {
        let xl = pts.iter().map(|q| q.0).fold(f64::INFINITY, f64::min);
        let xh = pts.iter().map(|q| q.0).fold(f64::NEG_INFINITY, f64::max);
        let cut_x = xl + (xh - xl).max(1.0) * 0.03;
        vec![(xl - 2.0, y_bot), (cut_x, y_bot), (cut_x, y_top), (xl - 2.0, y_top)]
    };
    let te_box = |pts: &[Pt]| -> Vec<Pt> {
        let xl = pts.iter().map(|q| q.0).fold(f64::INFINITY, f64::min);
        let xh = pts.iter().map(|q| q.0).fold(f64::NEG_INFINITY, f64::max);
        let cut_x = xh - (xh - xl).max(1.0) * te_margin;
        vec![(cut_x, y_bot), (xh + 2.0, y_bot), (xh + 2.0, y_top), (cut_x, y_top)]
    };
    let tip_le = tip_outer.as_ref().map(|t| le_box(t));
    let tip_te = tip_outer.as_ref().map(|t| te_box(t));
    add_extrude_or_loft("RibsLEProtect", &le_box(&root_outer), tip_le.as_deref(), p.span_mm + 2.0, "cut", None, Some(&["Ribs"]), false, -1.0, Some("one_body"))?;
    add_extrude_or_loft("RibsTEProtect", &te_box(&root_outer), tip_te.as_deref(), p.span_mm + 2.0, "cut", None, Some(&["Ribs"]), false, -1.0, Some("one_body"))?;

    // 3. Stations for spar, wire & 9g servo (wire stops at servo bay bottom + 45-deg roof)
    let (spar_x, spar_cy) = station_xy(&root_outer, p.spar_chord_pct);
    let (tip_spar_x, tip_spar_cy) = tip_outer
        .as_ref()
        .map(|t| {
            let (x, y) = station_xy(t, p.spar_chord_pct);
            (Some(x), Some(y))
        })
        .unwrap_or((None, None));

    let wire_dia = if p.enable_servo { p.wire_dia_mm } else { 0.0 };
    let servo_depth = if p.enable_servo { p.servo_bay_depth_mm } else { 0.0 };
    let mut wire_pct = (p.spar_chord_pct + 20.0).max(52.0).min(60.0);
    if ail_pct > 1.0 {
        wire_pct = wire_pct.min(100.0 - ail_pct - 10.0);
    }
    let (wire_x, wire_cy) = station_xy(&root_outer, wire_pct);
    let (tip_wire_x, tip_wire_cy) = tip_outer
        .as_ref()
        .map(|t| {
            let (x, y) = station_xy(t, wire_pct);
            (Some(x), Some(y))
        })
        .unwrap_or((None, None));

    let sv_len = 23.5;
    let sv_z_start = (0.5 * p.span_mm - 0.5 * sv_len).max(2.0);
    let sv_x_mid = 0.5 * (wire_x + tip_wire_x.unwrap_or(wire_x));
    let (yu_r, yl_r) = local_upper_lower(&root_outer, sv_x_mid);
    let (yl_mid_sv, yu_mid_sv) = if let Some(t) = tip_outer.as_ref() {
        let (yu_t, yl_t) = local_upper_lower(t, sv_x_mid);
        (0.5 * (yl_r + yl_t), 0.5 * (yu_r + yu_t))
    } else {
        (yl_r, yu_r)
    };
    let sv_target_y = (yl_mid_sv + servo_depth).min(yu_mid_sv - 2.2);
    let sv_actual_depth = (sv_target_y - yl_mid_sv).max(0.0);
    let sv_roof_h = sv_actual_depth
        .max(2.0)
        .min((p.span_mm - (sv_z_start + sv_len) - 2.0).max(2.0));

    let wire_span = if servo_depth > 0.1 && sv_actual_depth > 0.2 {
        sv_z_start
    } else {
        p.span_mm
    };
    let (wire_end_x, wire_end_cy) = match (tip_wire_x, tip_wire_cy) {
        (Some(tx), Some(ty)) if p.span_mm > 1e-3 => {
            let wf = wire_span / p.span_mm;
            (Some(wire_x + wf * (tx - wire_x)), Some(wire_cy + wf * (ty - wire_cy)))
        }
        _ => (None, None),
    };

    // Clearances out of Ribs (Vase Mode only for circular +1.5mm rings; Smooth Skin ribs fuse directly to sleeves!)
    if !is_smooth && p.spar_dia_mm > 0.0 {
        add_circle_feature("SparClearance", spar_x, spar_cy, tip_spar_x, tip_spar_cy, p.spar_dia_mm * 0.5 + 1.5, p.span_mm + 2.0, "cut", &["Ribs"], -1.0, Some("one_body"))?;
    }
    if !is_smooth && wire_dia > 0.0 {
        add_circle_feature("WireClearance", wire_x, wire_cy, wire_end_x, wire_end_cy, wire_dia * 0.5 + 1.5, wire_span + 1.0, "cut", &["Ribs"], -1.0, Some("one_body"))?;
    }
    if servo_depth > 0.1 && sv_actual_depth > 0.2 {
        let cw = 13.0;
        let rect = vec![(sv_x_mid - cw, y_bot), (sv_x_mid + cw, y_bot), (sv_x_mid + cw, y_top), (sv_x_mid - cw, y_top)];
        add_extrude_or_loft("ServoRibClearance", &rect, None, sv_len + sv_roof_h + 3.0, "cut", None, Some(&["Ribs"]), false, (sv_z_start - 1.5).max(1.0), Some("one_body"))?;
    }

    // 4. Adaptive lightening holes out of Ribs
    if p.lightening_holes > 0 {
        let xl = root_outer.iter().map(|q| q.0).fold(f64::INFINITY, f64::min);
        let xh = root_outer.iter().map(|q| q.0).fold(f64::NEG_INFINITY, f64::max);
        let cl = (xh - xl).max(1.0);
        let max_frac = (1.0 - te_margin - 0.05).min(0.84);
        let n_cand = p.lightening_holes + i64::from(p.spar_dia_mm > 0.0) + i64::from(wire_dia > 0.0);
        let mut circles = Vec::new();
        for idx in 0..n_cand {
            if circles.len() >= p.lightening_holes as usize {
                break;
            }
            let frac = if n_cand <= 1 {
                0.5 * (0.13 + max_frac)
            } else {
                0.13 + (max_frac - 0.13) * (idx as f64) / ((n_cand - 1) as f64)
            };
            let hx = xl + cl * frac;
            if p.spar_dia_mm > 0.0 && (hx - spar_x).abs() < p.spar_dia_mm * 0.5 + 8.0 {
                continue;
            }
            if wire_dia > 0.0 && (hx - wire_x).abs() < wire_dia * 0.5 + 6.0 {
                continue;
            }
            let (yu, yl) = local_upper_lower(&root_outer, hx);
            let lt = yu - yl;
            let rm = (lt * 0.33).min(lt * 0.5 - 2.0);
            if rm >= 1.5 {
                circles.push((hx, 0.5 * (yu + yl), rm));
            }
        }
        if !circles.is_empty() {
            run_cmd("sketch.create", json!({"plane": "XY", "offset": -1.0, "name": "LighteningHolesSk"}))?;
            for (hx, hy, rm) in circles {
                run_cmd("sketch.circle.center", json!({"center": [r4(hx), r4(hy)], "radius": r4(rm), "connect": false}))?;
            }
            run_cmd("sketch.finish", json!({}))?;
            run_cmd("solid.extrude", json!({"sketch": "LighteningHolesSk", "distance": r4(p.span_mm + 2.0), "operation": "cut", "targets": ["Ribs"], "touching": "one_body", "name": "LighteningHolesCut"}))?;
        }
    }

    // 5. Center fusion gap (Vase Mode only)
    if !is_smooth && p.center_gap_mm > 0.0 {
        let camber = |pts: &[Pt]| -> Vec<Pt> {
            let xl = pts.iter().map(|q| q.0).fold(f64::INFINITY, f64::min);
            let xh = pts.iter().map(|q| q.0).fold(f64::NEG_INFINITY, f64::max);
            let cl = (xh - xl).max(1.0);
            let hg = p.center_gap_mm * 0.5;
            let mut top_c = Vec::new();
            let mut bot_c = Vec::new();
            for i in 1..9 {
                let xc = xl + cl * (i as f64 / 9.0);
                let (yu, yl) = local_upper_lower(pts, xc);
                let ym = 0.5 * (yu + yl);
                top_c.push((xc, ym + hg));
                bot_c.push((xc, ym - hg));
            }
            let ys0 = top_c[0].1 - hg;
            let ys1 = top_c.last().unwrap().1 - hg;
            let mut out = Vec::new();
            out.push((xl - 2.0, ys0 + hg));
            out.extend_from_slice(&top_c);
            out.push((xh + 2.0, ys1 + hg));
            out.push((xh + 2.0, ys1 - hg));
            bot_c.reverse();
            out.extend_from_slice(&bot_c);
            out.push((xl - 2.0, ys0 - hg));
            out
        };
        let tip_cg = tip_outer.as_ref().map(|t| camber(t));
        add_extrude_or_loft("CenterGap", &camber(&root_outer), tip_cg.as_deref(), p.span_mm + 2.0, "cut", None, Some(&["Ribs"]), false, -1.0, Some("one_body"))?;
    }

    // 6. Combine Ribs with Wing (Cut for Vase Mode; Clip inside OverlapCore + Join for Smooth Skin)
    if is_smooth {
        let mut r_ov = offset_inward(&root_outer, wall_mm * 0.5);
        let mut t_ov = tip_outer.as_ref().map(|t| offset_inward(t, wall_mm * 0.5));
        if let Some(ref mut to) = t_ov {
            r_ov = resample_profile(&r_ov, 64);
            *to = resample_profile(to, 64);
        }
        add_extrude_or_loft(
            "OverlapCore",
            &r_ov,
            t_ov.as_deref(),
            p.span_mm,
            "new",
            Some("OverlapCore"),
            None,
            true,
            0.0,
            None,
        )?;
        run_cmd(
            "solid.combine",
            json!({"target": "Ribs", "tools": ["OverlapCore"], "operation": "intersect", "keep_tools": ail_pct > 1.0, "name": "ClipRibsInsideSkin"}),
        )?;
        run_cmd(
            "solid.combine",
            json!({"target": wing_name, "tools": ["Ribs"], "operation": "join", "keep_tools": false, "name": "JoinRibsIntoWing"}),
        )?;
    } else {
        run_cmd("solid.combine", json!({"target": wing_name, "tools": ["Ribs"], "operation": "cut", "keep_tools": false, "name": "CutRibsIntoWing"}))?;
    }

    // 7. Carbon Spar & Servo Wire Tunnels (Vase: cut + optional slot; Smooth Skin: closed annular sleeve + bore)
    if is_smooth {
        if p.spar_dia_mm > 0.0 {
            add_circle_feature("CarbonSpar_Sleeve", spar_x, spar_cy, tip_spar_x, tip_spar_cy, p.spar_dia_mm * 0.5 + wall_mm, p.span_mm, "join", &[wing_name], 0.0, None)?;
            add_circle_feature("CarbonSpar_Bore", spar_x, spar_cy, tip_spar_x, tip_spar_cy, p.spar_dia_mm * 0.5, p.span_mm + 1.0, "cut", &[wing_name], -0.5, None)?;
        }
        if wire_dia > 0.0 {
            add_circle_feature("ServoWire_Sleeve", wire_x, wire_cy, wire_end_x, wire_end_cy, wire_dia * 0.5 + wall_mm, wire_span, "join", &[wing_name], 0.0, None)?;
            add_circle_feature("ServoWire_Bore", wire_x, wire_cy, wire_end_x, wire_end_cy, wire_dia * 0.5, wire_span + 1.0, "cut", &[wing_name], -0.5, None)?;
        }
    } else {
        let cut_tunnel = |prefix: &str, rx: f64, ry: f64, tx: Option<f64>, ty: Option<f64>, dia: f64, len: f64, y_exit: f64| -> Result<(), PluginError> {
            add_circle_feature(&format!("{prefix}_Cyl"), rx, ry, tx, ty, dia * 0.5, len + 1.0, "cut", &[wing_name], -0.5, None)?;
            if p.tunnel_slots {
                let sh = p.rib_thickness_mm.max(0.05) * 0.5;
                let (y1r, y2r) = (y_exit.min(ry), y_exit.max(ry));
                let r_slot = vec![(rx - sh, y1r), (rx + sh, y1r), (rx + sh, y2r), (rx - sh, y2r)];
                let t_slot = match (tx, ty) {
                    (Some(txv), Some(tyv)) => {
                        let (y1t, y2t) = (y_exit.min(tyv), y_exit.max(tyv));
                        Some(vec![(txv - sh, y1t), (txv + sh, y1t), (txv + sh, y2t), (txv - sh, y2t)])
                    }
                    _ => None,
                };
                add_extrude_or_loft(&format!("{prefix}_Slot"), &r_slot, t_slot.as_deref(), len + 1.0, "cut", None, Some(&[wing_name]), false, -0.5, None)?;
            }
            Ok(())
        };
        if p.spar_dia_mm > 0.0 {
            cut_tunnel("CarbonSpar", spar_x, spar_cy, tip_spar_x, tip_spar_cy, p.spar_dia_mm, p.span_mm, y_top)?;
        }
        if wire_dia > 0.0 {
            cut_tunnel("ServoWire", wire_x, wire_cy, wire_end_x, wire_end_cy, wire_dia, wire_span, y_bot)?;
        }
    }

    // 8. 9g Servo Pocket + 45-deg sloped roof
    if servo_depth > 0.1 && sv_actual_depth > 0.2 {
        let hw = 11.5;
        let sy = min_y - 2.0;
        let pocket = vec![(sv_x_mid - hw, sy), (sv_x_mid + hw, sy), (sv_x_mid + hw, sv_target_y), (sv_x_mid - hw, sv_target_y)];
        add_extrude_or_loft("ServoBayBox", &pocket, None, sv_len, "cut", None, Some(&[wing_name]), false, sv_z_start, None)?;
        let roof_y = (yl_mid_sv - 0.5).max(sy + 0.5);
        let roof_top = vec![(sv_x_mid - hw, sy), (sv_x_mid + hw, sy), (sv_x_mid + hw, roof_y), (sv_x_mid - hw, roof_y)];
        add_extrude_or_loft("ServoBayRoof45", &pocket, Some(&roof_top), sv_roof_h, "cut", None, Some(&[wing_name]), false, sv_z_start + sv_len, None)?;
    }

    // 9. Male Joiner Lip (hollowed in Smooth Skin mode)
    if p.joiner_lip_mm > 0.5 {
        let lip_prof = tip_outer.as_deref().unwrap_or(&root_outer);
        let inset = offset_inward(lip_prof, 0.55);
        let taper_h = (p.joiner_lip_mm * 0.35).min(1.5);
        let straight_h = (p.joiner_lip_mm - taper_h).max(0.5);
        add_extrude_or_loft("JoinerTaper", lip_prof, Some(&inset), taper_h, "join", None, Some(&[wing_name]), true, p.span_mm, None)?;
        add_extrude_or_loft("JoinerLip", &inset, None, straight_h, "join", None, Some(&[wing_name]), true, p.span_mm + taper_h, None)?;
        if is_smooth {
            let lip_cav = offset_inward(lip_prof, 0.55 + wall_mm);
            add_extrude_or_loft("JoinerLipCavity", &lip_cav, None, p.joiner_lip_mm + 2.0, "cut", None, Some(&[wing_name]), true, p.span_mm - 0.5, None)?;
        }
    }

    // 10. V-Hinge Aileron Split (45-deg, with closed 1-wall hinge web in Smooth Skin mode)
    if ail_pct > 1.0 {
        let v_groove = |pts: &[Pt], exp: f64| -> Vec<Pt> {
            let xl = pts.iter().map(|q| q.0).fold(f64::INFINITY, f64::min);
            let xh = pts.iter().map(|q| q.0).fold(f64::NEG_INFINITY, f64::max);
            let hx = xh - (xh - xl).max(1.0) * (ail_pct / 100.0);
            let (yu, yl) = local_upper_lower(pts, hx);
            let spread = (yu - yl).max(2.0) * 0.75;
            vec![
                (hx - 0.5 - exp, yu + 4.0),
                (hx + 0.5 + exp, yu + 4.0),
                (hx + 0.5 + exp, yu - 0.4),
                (hx + spread + exp * 1.4, yl - 4.0),
                (hx - 0.5 - exp, yl - 4.0),
            ]
        };
        if is_smooth {
            let tip_vw = tip_outer.as_ref().map(|t| v_groove(t, wall_mm));
            add_extrude_or_loft("AileronClosingWeb", &v_groove(&root_outer, wall_mm), tip_vw.as_deref(), p.span_mm, "new", Some("AileronWeb"), None, false, 0.0, None)?;
            run_cmd("solid.combine", json!({"target": "AileronWeb", "tools": ["OverlapCore"], "operation": "intersect", "keep_tools": false, "name": "ClipAileronWeb"}))?;
            run_cmd("solid.combine", json!({"target": wing_name, "tools": ["AileronWeb"], "operation": "join", "keep_tools": false, "name": "JoinAileronWeb"}))?;
        }
        let tip_vg = tip_outer.as_ref().map(|t| v_groove(t, 0.0));
        let total_h = p.span_mm + p.joiner_lip_mm.max(0.0) + 2.0;
        add_extrude_or_loft("AileronVHinge", &v_groove(&root_outer, 0.0), tip_vg.as_deref(), total_h, "cut", None, Some(&[wing_name]), false, -1.0, Some("separate"))?;
    }

    Ok(json!({"status": "ok", "body": wing_name, "mode": if is_smooth { "smooth_skin" } else { "vase" }}))
}

struct PrintWingPlugin;

impl Guest for PrintWingPlugin {
    fn execute(entry: String, params: String) -> Result<String, PluginError> {
        if entry != "generate-wing" {
            return Err(PluginError::InvalidInput(FieldFailure {
                field: "entry".into(),
                reason: format!("Unknown entry '{entry}'"),
            }));
        }
        let input: WingInput = serde_json::from_str(&params).map_err(|e| {
            PluginError::InvalidInput(FieldFailure {
                field: "params".into(),
                reason: e.to_string(),
            })
        })?;
        let out = build_wing(&input).map_err(|e| match e {
            PluginError::CommandFailed(cf) => PluginError::CommandFailed(CommandFailure {
                command: cf.command,
                reason: cf.reason,
            }),
            other => other,
        })?;
        Ok(out.to_string())
    }
}

export!(PrintWingPlugin);
