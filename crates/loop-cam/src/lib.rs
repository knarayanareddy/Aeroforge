//! CAM planning and stock-removal simulation for the `mounting_plate` family.
//!
//! This crate produces a deterministic 2.5-D milling plan from the plate
//! geometry, parses the generated G-code, simulates stock removal on a
//! heightmap, and rejects any plan that cuts the finished part.
//!
//! It is a starting plan and safety screen. It is not a post-processor,
//! machine certification, or a holder/fixture collision simulation.

use std::fmt::Write as _;

use serde::{Deserialize, Serialize};

pub const CAM_PLAN_SCHEMA: &str = "loop.cam-plan.v1";
pub const STOCK_SIMULATION_SCHEMA: &str = "loop.stock-simulation.v1";
pub const CAM_GENERATOR_VERSION: &str = "0.1.0";

/// Boundary tolerance used to keep tangent toolpaths out of cell classes.
const GRID_TOLERANCE_MM: f64 = 0.05;
/// A finished top surface must stay above this depth to count as intact.
const TOP_TOLERANCE_MM: f64 = 0.1;
/// Extra through depth below the plate bottom.
const THROUGH_ALLOWANCE_MM: f64 = 0.5;
/// Line segments used for each 90-degree corner arc.
const ARC_SEGMENTS_PER_QUARTER: usize = 32;

/// Plate dimensions in millimetres. The plate occupies x in [0, L], y in [0, W],
/// z in [0, T] in CAD coordinates. Machining coordinates put the stock top at
/// Z = 0 and the finished plate at Z in [-T, 0].
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct PlateDimensions {
    pub length_mm: f64,
    pub width_mm: f64,
    pub thickness_mm: f64,
    pub corner_radius_mm: f64,
    pub hole_diameter_mm: f64,
    pub hole_inset_mm: f64,
    pub hole_count: u32,
}

/// CAM settings in millimetres, millimetres per minute, and RPM.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct CamSettings {
    pub profile_tool_diameter_mm: f64,
    pub drill_diameter_mm: Option<f64>,
    pub feed_mm_min: f64,
    pub plunge_mm_min: f64,
    pub spindle_rpm: f64,
    pub stock_margin_mm: f64,
    pub max_depth_per_pass_mm: f64,
    pub safe_z_mm: f64,
    pub simulation_grid_mm: f64,
    pub min_clearance_mm: f64,
}

impl Default for CamSettings {
    fn default() -> Self {
        Self {
            profile_tool_diameter_mm: 6.0,
            drill_diameter_mm: None,
            feed_mm_min: 600.0,
            plunge_mm_min: 150.0,
            spindle_rpm: 12_000.0,
            stock_margin_mm: 3.0,
            max_depth_per_pass_mm: 2.0,
            safe_z_mm: 5.0,
            simulation_grid_mm: 1.0,
            min_clearance_mm: 2.0,
        }
    }
}

/// Complete CAM output. `plan` and `simulation` are JSON objects written to
/// `cam-plan.json` and `stock-simulation.json`. `gcode` is written to
/// `part.gcode`.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CamArtifacts {
    pub passed: bool,
    pub gcode: String,
    pub plan: serde_json::Value,
    pub simulation: serde_json::Value,
    pub violations: Vec<String>,
    pub operations: u32,
    pub tools: u32,
    pub estimated_cut_length_mm: f64,
}

#[derive(Debug, thiserror::Error)]
pub enum CamError {
    #[error("invalid CAM input: {0}")]
    InvalidInput(String),
    #[error("CAM simulation failed: {0}")]
    Simulation(String),
}

/// Axis-aligned bounds in millimetres, using the same shape as the geometry QA
/// contract: `{"x":[min,max],"y":[min,max],"z":[min,max]}`.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct BoundsMm {
    pub x: [f64; 2],
    pub y: [f64; 2],
    pub z: [f64; 2],
}

/// Boolean safety checks from the stock-removal simulation.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq, Eq)]
pub struct SimulationChecks {
    pub finite_coordinates: bool,
    pub gcode_syntax: bool,
    pub gcode_markers: bool,
    pub rapid_clearance: bool,
    pub cutting_moves_within_stock: bool,
    pub collision_free: bool,
    pub holes_cleared: bool,
    pub stock_cleared: bool,
}

/// Human review state attached to every CAM plan and stock simulation.
///
/// A passing simulation is a safety screen, never permission to cut metal.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq, Eq)]
pub struct CamReview {
    pub human_review_required: bool,
    pub human_review_status: String,
    pub cut_authorized: bool,
    pub warning: String,
}

impl CamReview {
    /// The engine never marks a plan reviewed or authorized; only a human can.
    pub fn pending() -> Self {
        Self {
            human_review_required: true,
            human_review_status: "pending".to_string(),
            cut_authorized: false,
            warning: "NOT AUTHORIZED TO CUT METAL. Simulation pass is not human approval. A qualified human machinist must review tooling, work holding, fixture, clamps, feeds, speeds, G-code, and the machine post before any cut.".to_string(),
        }
    }
}

/// Result of simulating arbitrary G-code on the mounting-plate stock model.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct SimulationReport {
    pub schema: String,
    pub passed: bool,
    pub grid_mm: f64,
    pub stock_bounds_mm: BoundsMm,
    pub cells: usize,
    pub target_solid_cells: usize,
    pub hole_cells: usize,
    pub extra_stock_cells: usize,
    pub overcut_cells: usize,
    pub uncut_hole_cells: usize,
    pub extra_stock_cells_remaining: usize,
    pub cutting_moves: usize,
    pub rapid_moves: usize,
    pub tool_changes: usize,
    pub cutting_length_mm: f64,
    pub checks: SimulationChecks,
    pub violations: Vec<String>,
    pub review: CamReview,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum CellKind {
    Outside,
    Buffer,
    TargetSolid,
    Hole,
    ExtraStock,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Motion {
    Rapid,
    Linear,
    ArcCw,
    ArcCcw,
}

/// Plan drilling and profile milling from the plate geometry, simulate stock
/// removal, and return a passing artifact only when every check passes.
///
/// Invalid inputs return `Err(CamError::InvalidInput(..))`. A valid input whose
/// generated plan fails a safety gate returns `Ok(CamArtifacts { passed: false, .. })`
/// so the caller can record the failed plan and violations.
pub fn plan_plate_cam(
    plate: &PlateDimensions,
    settings: &CamSettings,
) -> Result<CamArtifacts, CamError> {
    validate_inputs(plate, settings)?;
    let gcode = generate_gcode(plate, settings);
    let simulation = simulate_gcode(plate, settings, &gcode)?;

    let tool_radius = settings.profile_tool_diameter_mm / 2.0;
    let drill_diameter = effective_drill_diameter(plate, settings);
    let depth_mm = plate.thickness_mm + THROUGH_ALLOWANCE_MM;
    let stepdown = settings.max_depth_per_pass_mm.min(depth_mm);
    let pass_count = (depth_mm / stepdown).ceil().max(1.0) as usize;
    let pass_depths: Vec<f64> = (1..=pass_count)
        .map(|index| round3(-(depth_mm.min(index as f64 * stepdown))))
        .collect();
    let contour = build_offset_contour(plate, tool_radius);
    let centers = hole_centers(plate);
    let stock_margin = settings.stock_margin_mm;
    let stock_bounds = BoundsMm {
        x: [-stock_margin, plate.length_mm + stock_margin],
        y: [-stock_margin, plate.width_mm + stock_margin],
        z: [-plate.thickness_mm, 0.0],
    };

    let plan_checks = serde_json::json!({
        "finite_coordinates": simulation.checks.finite_coordinates,
        "gcode_markers": simulation.checks.gcode_markers,
        "rapid_clearance": simulation.checks.rapid_clearance,
        "cutting_moves_within_stock": simulation.checks.cutting_moves_within_stock,
        "collision_free": simulation.checks.collision_free,
        "holes_cleared": simulation.checks.holes_cleared,
        "stock_cleared": simulation.checks.stock_cleared,
        "stock_removal_simulation": simulation.passed,
        "gcode_matches_plan": simulation.checks.gcode_syntax
            && simulation.checks.gcode_markers
            && simulation.tool_changes == 2
            && simulation.cutting_length_mm > 0.0,
    });
    let passed = plan_checks
        .as_object()
        .map(|object| object.values().all(|value| value.as_bool() == Some(true)))
        .unwrap_or(false)
        && simulation.passed
        && simulation.violations.is_empty();

    let plan = serde_json::json!({
        "schema": CAM_PLAN_SCHEMA,
        "generator": { "name": "loop-cam", "version": CAM_GENERATOR_VERSION },
        "warning": "2.5-D starting plan only. Stock simulation checks the part and stock; it does not model the tool holder, fixture, machine dynamics, or controller dialect. Simulation pass is not human approval; do not cut metal until a qualified human machinist reviews the setup, tooling, feeds, speeds, G-code, and post-processor.",
        "review": CamReview::pending(),
        "units": "mm",
        "coordinate_system": {
            "name": "mill_xyz_2_5d",
            "description": "X/Y match the plate CAD axes. Stock top is Z=0, stock bottom is Z=-T. The finished plate occupies Z in [-T, 0].",
            "plate_bounds_mm": { "x": [0.0, plate.length_mm], "y": [0.0, plate.width_mm], "z": [-plate.thickness_mm, 0.0] }
        },
        "stock_bounds_mm": stock_bounds,
        "plate": plate,
        "settings": settings,
        "tools": [
            {
                "id": "T1",
                "number": 1,
                "type": "end_mill",
                "name": "profile end mill",
                "diameter_mm": round3(settings.profile_tool_diameter_mm),
                "flutes": 2,
                "spindle_rpm": round3(settings.spindle_rpm),
                "feed_mm_min": round3(settings.feed_mm_min),
                "plunge_mm_min": round3(settings.plunge_mm_min)
            },
            {
                "id": "T2",
                "number": 2,
                "type": "drill",
                "name": "through-hole drill",
                "diameter_mm": round3(drill_diameter),
                "flutes": 2,
                "spindle_rpm": round3(settings.spindle_rpm),
                "feed_mm_min": round3(settings.plunge_mm_min),
                "plunge_mm_min": round3(settings.plunge_mm_min)
            }
        ],
        "operations": [
            {
                "id": "drill_holes",
                "type": "drill",
                "tool": "T2",
                "hole_count": 4,
                "diameter_mm": round3(drill_diameter),
                "centers_mm": centers.iter().map(|(x, y)| serde_json::json!([round3(*x), round3(*y)])).collect::<Vec<_>>(),
                "depth_mm": round3(-depth_mm),
                "cut_length_mm": round3(4.0 * depth_mm)
            },
            {
                "id": "profile_outer",
                "type": "profile",
                "tool": "T1",
                "tool_radius_mm": round3(tool_radius),
                "offset_mm": round3(tool_radius),
                "pass_count": pass_count,
                "pass_depths_mm": pass_depths,
                "start_mm": [round3(contour[0].0), round3(contour[0].1)],
                "contour_points": contour.len(),
                "cut_length_mm": round3(polyline_length(&contour) * pass_count as f64)
            }
        ],
        "estimated_cut_length_mm": round3(simulation.cutting_length_mm),
        "checks": plan_checks,
        "violations": simulation.violations,
        "passed": passed,
    });

    let operations = 2;
    let tools = 2;
    Ok(CamArtifacts {
        passed,
        gcode,
        plan,
        simulation: serde_json::to_value(&simulation)
            .map_err(|error| CamError::Simulation(format!("cannot serialize simulation: {error}")))?,
        violations: simulation.violations,
        operations,
        tools,
        estimated_cut_length_mm: simulation.cutting_length_mm,
    })
}

/// Simulate arbitrary G-code against the mounting-plate stock model.
///
/// The parser supports the modal milling subset used by the planner: `G0`,
/// `G1`, `G2`, `G3` (I/J center offsets), `G17`, `G21`, `G90`, `G94`, `F`, `S`,
/// `T`, and `M3/M5/M6/M30/M2`. Rapids with XY motion must stay at or above the
/// safe Z height. Any cutting move that enters the finished plate outside the
/// four intended holes is reported as an overcut/collision violation.
pub fn simulate_gcode(
    plate: &PlateDimensions,
    settings: &CamSettings,
    gcode: &str,
) -> Result<SimulationReport, CamError> {
    validate_inputs(plate, settings)?;
    let mut grid = build_grid(plate, settings);
    let safe_z = settings.safe_z_mm;
    let stock_margin = settings.stock_margin_mm;
    let profile_radius = settings.profile_tool_diameter_mm / 2.0;
    let drill_radius = effective_drill_diameter(plate, settings) / 2.0;
    let stock_x_min = -stock_margin;
    let stock_y_min = -stock_margin;
    let stock_x_max = plate.length_mm + stock_margin;
    let stock_y_max = plate.width_mm + stock_margin;
    let stock_radius = plate.corner_radius_mm + stock_margin;

    let mut heights = vec![0.0_f64; grid.kinds.len()];
    let mut state = MachineState {
        x: 0.0,
        y: 0.0,
        z: 0.0,
        motion: Motion::Rapid,
        feed: None,
        spindle_rpm: None,
        active_tool: 1,
    };
    let mut cutting_moves = 0_usize;
    let mut rapid_moves = 0_usize;
    let mut tool_changes = 0_usize;
    let mut cutting_length = 0.0_f64;
    let mut rapid_ok = true;
    let mut within_stock_ok = true;
    let mut syntax_ok = true;
    let mut parse_violations: Vec<String> = Vec::new();
    let mut saw_program_end = false;

    let lines: Vec<&str> = gcode.lines().collect();
    for (line_index, raw_line) in lines.iter().enumerate() {
        let line_number = line_index + 1;
        let block = strip_comments(raw_line);
        let block = block.trim();
        if block.is_empty() || block == "%" {
            continue;
        }
        let words = parse_words(block)
            .map_err(|message| CamError::Simulation(format!("invalid G-code at line {line_number}: {message}")))?;
        if words.is_empty() {
            continue;
        }

        let mut explicit_motion: Option<Motion> = None;
        let mut x_word: Option<f64> = None;
        let mut y_word: Option<f64> = None;
        let mut z_word: Option<f64> = None;
        let mut i_word: Option<f64> = None;
        let mut j_word: Option<f64> = None;
        let mut k_word: Option<f64> = None;
        let mut r_word: Option<f64> = None;
        let mut m_words: Vec<i32> = Vec::new();
        let mut t_word: Option<i32> = None;

        for (letter, value) in words {
            match letter {
                'G' => {
                    if !value.is_finite() || (value - value.round()).abs() > 1e-9 {
                        return Err(CamError::Simulation(format!(
                            "invalid G word {value} at line {line_number}"
                        )));
                    }
                    match value.round() as i32 {
                        0 => explicit_motion = Some(Motion::Rapid),
                        1 => explicit_motion = Some(Motion::Linear),
                        2 => explicit_motion = Some(Motion::ArcCw),
                        3 => explicit_motion = Some(Motion::ArcCcw),
                        17 | 21 | 40 | 49 | 54 | 80 | 90 | 94 => {}
                        other => {
                            return Err(CamError::Simulation(format!(
                                "unsupported G{other} at line {line_number}"
                            )));
                        }
                    }
                }
                'M' => {
                    if !value.is_finite() || (value - value.round()).abs() > 1e-9 {
                        return Err(CamError::Simulation(format!(
                            "invalid M word {value} at line {line_number}"
                        )));
                    }
                    m_words.push(value.round() as i32);
                }
                'X' => x_word = Some(value),
                'Y' => y_word = Some(value),
                'Z' => z_word = Some(value),
                'I' => i_word = Some(value),
                'J' => j_word = Some(value),
                'K' => k_word = Some(value),
                'R' => r_word = Some(value),
                'F' => {
                    if !value.is_finite() || value <= 0.0 {
                        return Err(CamError::Simulation(format!(
                            "feed rate must be finite and positive at line {line_number}"
                        )));
                    }
                    state.feed = Some(value);
                }
                'S' => {
                    if !value.is_finite() || value <= 0.0 {
                        return Err(CamError::Simulation(format!(
                            "spindle speed must be finite and positive at line {line_number}"
                        )));
                    }
                    state.spindle_rpm = Some(value);
                }
                'T' => {
                    if !value.is_finite() || (value - value.round()).abs() > 1e-9 {
                        return Err(CamError::Simulation(format!(
                            "invalid tool number at line {line_number}"
                        )));
                    }
                    let tool = value.round() as i32;
                    if tool != 1 && tool != 2 {
                        return Err(CamError::Simulation(format!(
                            "unsupported tool T{tool} at line {line_number}"
                        )));
                    }
                    t_word = Some(tool);
                }
                other => {
                    return Err(CamError::Simulation(format!(
                        "unsupported word {other} at line {line_number}"
                    )));
                }
            }
        }

        if let Some(tool) = t_word {
            state.active_tool = tool;
        }
        if explicit_motion.is_some() {
            state.motion = explicit_motion.unwrap_or(state.motion);
        }
        for m in m_words {
            match m {
                2 | 30 => saw_program_end = true,
                6 => tool_changes += 1,
                0 | 1 | 3 | 5 | 7 | 8 | 9 => {}
                other => {
                    return Err(CamError::Simulation(format!(
                        "unsupported M{other} at line {line_number}"
                    )));
                }
            }
        }

        let has_axis_word = x_word.is_some() || y_word.is_some() || z_word.is_some();
        let has_arc_word = i_word.is_some() || j_word.is_some() || k_word.is_some() || r_word.is_some();
        if !has_axis_word && !has_arc_word {
            continue;
        }
        if state.motion != Motion::Rapid && state.feed.is_none() {
            syntax_ok = false;
            parse_violations.push(format!(
                "gcode_syntax: cutting move at line {line_number} has no modal feed rate"
            ));
        }

        let target_x = x_word.unwrap_or(state.x);
        let target_y = y_word.unwrap_or(state.y);
        let target_z = z_word.unwrap_or(state.z);
        if !target_x.is_finite() || !target_y.is_finite() || !target_z.is_finite() {
            return Err(CamError::Simulation(format!(
                "non-finite coordinate at line {line_number}"
            )));
        }
        let tool_radius = if state.active_tool == 2 {
            drill_radius
        } else {
            profile_radius
        };
        let max_allowed_outside_stock = (tool_radius - stock_margin).max(0.0) + 0.01;

        match state.motion {
            Motion::Rapid => {
                let xy_changed = (target_x - state.x).abs() > 1e-12 || (target_y - state.y).abs() > 1e-12;
                let changed = xy_changed || (target_z - state.z).abs() > 1e-12;
                if changed {
                    rapid_moves += 1;
                }
                if xy_changed && (state.z < safe_z - 1e-6 || target_z < safe_z - 1e-6) {
                    rapid_ok = false;
                    parse_violations.push(format!(
                        "rapid_clearance: rapid XY move at line {line_number} starts or ends below safe Z {safe_z:.3} mm"
                    ));
                }
            }
            Motion::Linear => {
                cutting_moves += 1;
                let dx = target_x - state.x;
                let dy = target_y - state.y;
                let dz = target_z - state.z;
                let length = (dx * dx + dy * dy + dz * dz).sqrt();
                cutting_length += length;
                let sample_step = (settings.simulation_grid_mm * 0.5).max(1e-6);
                let steps = ((length / sample_step).ceil() as usize).max(1);
                let mut block_within_stock = true;
                let mut first_bad: Option<(f64, f64)> = None;
                for index in 0..=steps {
                    let t = index as f64 / steps as f64;
                    let sx = state.x + dx * t;
                    let sy = state.y + dy * t;
                    let sz = state.z + dz * t;
                    if !inside_rounded_rect(
                        sx,
                        sy,
                        stock_x_min - max_allowed_outside_stock,
                        stock_y_min - max_allowed_outside_stock,
                        stock_x_max + max_allowed_outside_stock,
                        stock_y_max + max_allowed_outside_stock,
                        stock_radius + max_allowed_outside_stock,
                    ) {
                        block_within_stock = false;
                        first_bad.get_or_insert((sx, sy));
                    }
                    grid.remove_disk(&mut heights, sx, sy, tool_radius, sz);
                }
                if !block_within_stock {
                    within_stock_ok = false;
                    let (bx, by) = first_bad.unwrap_or((target_x, target_y));
                    parse_violations.push(format!(
                        "cutting_moves_within_stock: cutting move at line {line_number} leaves the allowed stock area near ({bx:.3}, {by:.3}) mm"
                    ));
                }
            }
            Motion::ArcCw | Motion::ArcCcw => {
                cutting_moves += 1;
                if k_word.is_some() {
                    return Err(CamError::Simulation(format!(
                        "arc K words are not supported in G17 at line {line_number}"
                    )));
                }
                if i_word.is_none() && j_word.is_none() {
                    if r_word.is_some() {
                        return Err(CamError::Simulation(format!(
                            "arc R format is not supported; use I/J center offsets at line {line_number}"
                        )));
                    }
                    return Err(CamError::Simulation(format!(
                        "arc needs I/J center offsets at line {line_number}"
                    )));
                }
                let cx = state.x + i_word.unwrap_or(0.0);
                let cy = state.y + j_word.unwrap_or(0.0);
                let radius = ((state.x - cx).powi(2) + (state.y - cy).powi(2)).sqrt();
                let end_radius = ((target_x - cx).powi(2) + (target_y - cy).powi(2)).sqrt();
                if radius < 1e-9 || (radius - end_radius).abs() > 1e-3_f64.max(radius * 1e-4) {
                    return Err(CamError::Simulation(format!(
                        "arc center/end radius mismatch at line {line_number}"
                    )));
                }
                let start_angle = (state.y - cy).atan2(state.x - cx);
                let end_angle = (target_y - cy).atan2(target_x - cx);
                let two_pi = std::f64::consts::TAU;
                let mut sweep = if state.motion == Motion::ArcCcw {
                    (end_angle - start_angle).rem_euclid(two_pi)
                } else {
                    -((start_angle - end_angle).rem_euclid(two_pi))
                };
                let same_endpoint = (target_x - state.x).abs() <= 1e-12 && (target_y - state.y).abs() <= 1e-12;
                if sweep.abs() < 1e-12 || (same_endpoint && sweep.abs() < 1e-9) {
                    sweep = if state.motion == Motion::ArcCcw { two_pi } else { -two_pi };
                }
                cutting_length += radius * sweep.abs();
                let sample_step = (settings.simulation_grid_mm * 0.5).max(1e-6);
                let steps = ((radius * sweep.abs() / sample_step).ceil() as usize).max(4);
                let mut block_within_stock = true;
                for index in 0..=steps {
                    let t = index as f64 / steps as f64;
                    let angle = start_angle + sweep * t;
                    let sx = cx + radius * angle.cos();
                    let sy = cy + radius * angle.sin();
                    let sz = state.z + (target_z - state.z) * t;
                    if !inside_rounded_rect(
                        sx,
                        sy,
                        stock_x_min - max_allowed_outside_stock,
                        stock_y_min - max_allowed_outside_stock,
                        stock_x_max + max_allowed_outside_stock,
                        stock_y_max + max_allowed_outside_stock,
                        stock_radius + max_allowed_outside_stock,
                    ) {
                        block_within_stock = false;
                    }
                    grid.remove_disk(&mut heights, sx, sy, tool_radius, sz);
                }
                if !block_within_stock {
                    within_stock_ok = false;
                    parse_violations.push(format!(
                        "cutting_moves_within_stock: cutting move at line {line_number} leaves the allowed stock area"
                    ));
                }
            }
        }

        state.x = target_x;
        state.y = target_y;
        state.z = target_z;
    }

    let markers_ok = gcode_markers_ok(gcode) && saw_program_end;
    let mut violations = parse_violations;
    if !markers_ok {
        violations.push(
            "gcode_markers: program must start with %, contain M30 (or M2), and end with %".to_string(),
        );
    }

    let mut overcut_cells = 0_usize;
    let mut uncut_hole_cells = 0_usize;
    let mut extra_stock_cells_remaining = 0_usize;
    for (index, kind) in grid.kinds.iter().enumerate() {
        let top = heights[index];
        match kind {
            CellKind::TargetSolid => {
                if top < -TOP_TOLERANCE_MM {
                    overcut_cells += 1;
                }
            }
            CellKind::Hole => {
                if top > -plate.thickness_mm + TOP_TOLERANCE_MM {
                    uncut_hole_cells += 1;
                }
            }
            CellKind::ExtraStock => {
                if top > -plate.thickness_mm + TOP_TOLERANCE_MM {
                    extra_stock_cells_remaining += 1;
                }
            }
            CellKind::Outside | CellKind::Buffer => {}
        }
    }
    if overcut_cells > 0 {
        violations.push(format!(
            "collision_free: {overcut_cells} finished-part cell(s) were cut more than {TOP_TOLERANCE_MM} mm below the top surface"
        ));
    }
    if uncut_hole_cells > 0 {
        violations.push(format!(
            "holes_cleared: {uncut_hole_cells} hole cell(s) were not cut through the stock"
        ));
    }
    if extra_stock_cells_remaining > 0 {
        violations.push(format!(
            "stock_cleared: {extra_stock_cells_remaining} extra-stock cell(s) were not cleared through the stock"
        ));
    }

    let checks = SimulationChecks {
        finite_coordinates: true,
        gcode_syntax: syntax_ok,
        gcode_markers: markers_ok,
        rapid_clearance: rapid_ok,
        cutting_moves_within_stock: within_stock_ok,
        collision_free: overcut_cells == 0,
        holes_cleared: uncut_hole_cells == 0,
        stock_cleared: extra_stock_cells_remaining == 0,
    };
    let passed = checks.finite_coordinates
        && checks.gcode_syntax
        && checks.gcode_markers
        && checks.rapid_clearance
        && checks.cutting_moves_within_stock
        && checks.collision_free
        && checks.holes_cleared
        && checks.stock_cleared
        && violations.is_empty();

    Ok(SimulationReport {
        schema: STOCK_SIMULATION_SCHEMA.to_string(),
        passed,
        grid_mm: settings.simulation_grid_mm,
        stock_bounds_mm: BoundsMm {
            x: [stock_x_min, stock_x_max],
            y: [stock_y_min, stock_y_max],
            z: [-plate.thickness_mm, 0.0],
        },
        cells: grid.cells,
        target_solid_cells: grid.target_solid_cells,
        hole_cells: grid.hole_cells,
        extra_stock_cells: grid.extra_stock_cells,
        overcut_cells,
        uncut_hole_cells,
        extra_stock_cells_remaining,
        cutting_moves,
        rapid_moves,
        tool_changes,
        cutting_length_mm: round3(cutting_length),
        checks,
        violations,
        review: CamReview::pending(),
    })
}

#[derive(Debug, Clone)]
struct Grid {
    x_min: f64,
    y_min: f64,
    grid: f64,
    nx: usize,
    ny: usize,
    kinds: Vec<CellKind>,
    cells: usize,
    target_solid_cells: usize,
    hole_cells: usize,
    extra_stock_cells: usize,
}

impl Grid {
    /// Remove material in a flat-end-mill disk at tool tip height `z`.
    fn remove_disk(&mut self, heights: &mut [f64], x: f64, y: f64, radius: f64, z: f64) {
        if self.nx == 0 || self.ny == 0 {
            return;
        }
        let ix_lo = ((((x - radius - self.x_min) / self.grid).floor() as isize) - 1).max(0);
        let ix_hi = ((((x + radius - self.x_min) / self.grid).ceil() as isize) + 1)
            .min(self.nx as isize - 1);
        let iy_lo = ((((y - radius - self.y_min) / self.grid).floor() as isize) - 1).max(0);
        let iy_hi = ((((y + radius - self.y_min) / self.grid).ceil() as isize) + 1)
            .min(self.ny as isize - 1);
        let radius_sq = radius * radius + 1e-9;
        for iy in iy_lo..=iy_hi {
            let cy = self.y_min + (iy as f64 + 0.5) * self.grid;
            let dy = cy - y;
            for ix in ix_lo..=ix_hi {
                let index = iy as usize * self.nx + ix as usize;
                if self.kinds[index] == CellKind::Outside {
                    continue;
                }
                let cx = self.x_min + (ix as f64 + 0.5) * self.grid;
                let dx = cx - x;
                if dx * dx + dy * dy <= radius_sq && z < heights[index] {
                    heights[index] = z;
                }
            }
        }
    }
}

fn build_grid(plate: &PlateDimensions, settings: &CamSettings) -> Grid {
    let grid = settings.simulation_grid_mm;
    let margin = settings.stock_margin_mm;
    let x_min = -margin;
    let y_min = -margin;
    let x_max = plate.length_mm + margin;
    let y_max = plate.width_mm + margin;
    let nx = (((x_max - x_min) / grid).floor() as usize).max(1);
    let ny = (((y_max - y_min) / grid).floor() as usize).max(1);
    let stock_radius = plate.corner_radius_mm + margin;
    let hole_r = plate.hole_diameter_mm / 2.0;
    let centers = hole_centers(plate);
    let eps = GRID_TOLERANCE_MM;

    let mut kinds = vec![CellKind::Outside; nx * ny];
    let mut cells = 0_usize;
    let mut target_solid_cells = 0_usize;
    let mut hole_cells = 0_usize;
    let mut extra_stock_cells = 0_usize;
    for iy in 0..ny {
        let y = y_min + (iy as f64 + 0.5) * grid;
        for ix in 0..nx {
            let x = x_min + (ix as f64 + 0.5) * grid;
            let index = iy * nx + ix;
            if !inside_rounded_rect(x, y, x_min, y_min, x_max, y_max, stock_radius) {
                continue;
            }
            cells += 1;
            let in_hole_core = centers
                .iter()
                .any(|(cx, cy)| (x - cx).powi(2) + (y - cy).powi(2) < (hole_r - eps).max(0.0).powi(2));
            let near_hole = centers
                .iter()
                .any(|(cx, cy)| (x - cx).powi(2) + (y - cy).powi(2) <= (hole_r + eps).powi(2));
            let inside_plate_inset = inside_rounded_rect(
                x,
                y,
                eps,
                eps,
                plate.length_mm - eps,
                plate.width_mm - eps,
                (plate.corner_radius_mm - eps).max(0.0),
            );
            let inside_plate_expanded = inside_rounded_rect(
                x,
                y,
                -eps,
                -eps,
                plate.length_mm + eps,
                plate.width_mm + eps,
                plate.corner_radius_mm + eps,
            );
            let inside_stock_inset = inside_rounded_rect(
                x,
                y,
                x_min + eps,
                y_min + eps,
                x_max - eps,
                y_max - eps,
                (stock_radius - eps).max(0.0),
            );
            let kind = if in_hole_core {
                hole_cells += 1;
                CellKind::Hole
            } else if inside_plate_inset && !near_hole {
                target_solid_cells += 1;
                CellKind::TargetSolid
            } else if inside_stock_inset && !inside_plate_expanded && !near_hole {
                extra_stock_cells += 1;
                CellKind::ExtraStock
            } else {
                CellKind::Buffer
            };
            kinds[index] = kind;
        }
    }
    Grid {
        x_min,
        y_min,
        grid,
        nx,
        ny,
        kinds,
        cells,
        target_solid_cells,
        hole_cells,
        extra_stock_cells,
    }
}

#[derive(Debug)]
struct MachineState {
    x: f64,
    y: f64,
    z: f64,
    motion: Motion,
    feed: Option<f64>,
    spindle_rpm: Option<f64>,
    active_tool: i32,
}

fn validate_inputs(plate: &PlateDimensions, settings: &CamSettings) -> Result<(), CamError> {
    for (name, value) in [
        ("length_mm", plate.length_mm),
        ("width_mm", plate.width_mm),
        ("thickness_mm", plate.thickness_mm),
        ("corner_radius_mm", plate.corner_radius_mm),
        ("hole_diameter_mm", plate.hole_diameter_mm),
        ("hole_inset_mm", plate.hole_inset_mm),
        (
            "profile_tool_diameter_mm",
            settings.profile_tool_diameter_mm,
        ),
        ("feed_mm_min", settings.feed_mm_min),
        ("plunge_mm_min", settings.plunge_mm_min),
        ("spindle_rpm", settings.spindle_rpm),
        ("stock_margin_mm", settings.stock_margin_mm),
        ("max_depth_per_pass_mm", settings.max_depth_per_pass_mm),
        ("safe_z_mm", settings.safe_z_mm),
        ("simulation_grid_mm", settings.simulation_grid_mm),
        ("min_clearance_mm", settings.min_clearance_mm),
    ] {
        if !value.is_finite() {
            return Err(CamError::InvalidInput(format!("{name} must be finite")));
        }
    }
    if let Some(value) = settings.drill_diameter_mm {
        if !value.is_finite() {
            return Err(CamError::InvalidInput(
                "drill_diameter_mm must be finite".to_string(),
            ));
        }
    }
    if plate.hole_count != 4 {
        return Err(CamError::InvalidInput(
            "hole_count must be exactly 4".to_string(),
        ));
    }
    if plate.length_mm <= 0.0 || plate.width_mm <= 0.0 || plate.thickness_mm <= 0.0 {
        return Err(CamError::InvalidInput(
            "plate length, width, and thickness must be positive".to_string(),
        ));
    }
    if plate.hole_diameter_mm <= 0.0 {
        return Err(CamError::InvalidInput(
            "hole_diameter_mm must be positive".to_string(),
        ));
    }
    let min_side = plate.length_mm.min(plate.width_mm);
    if plate.corner_radius_mm < 0.0 || plate.corner_radius_mm > min_side / 2.0 + 1e-12 {
        return Err(CamError::InvalidInput(
            "corner_radius_mm must be between 0 and half the shorter side".to_string(),
        ));
    }
    let hole_r = plate.hole_diameter_mm / 2.0;
    let inset = plate.hole_inset_mm;
    if inset - hole_r < 0.001
        || plate.length_mm - 2.0 * inset - plate.hole_diameter_mm < 0.001
        || plate.width_mm - 2.0 * inset - plate.hole_diameter_mm < 0.001
    {
        return Err(CamError::InvalidInput(
            "holes need at least 1 mm wall to the plate edges and to each other".to_string(),
        ));
    }
    if inset - hole_r - plate.corner_radius_mm < 0.001 {
        return Err(CamError::InvalidInput(
            "hole edge must clear the corner fillet by at least 1 mm".to_string(),
        ));
    }
    if settings.profile_tool_diameter_mm <= 0.0 || settings.profile_tool_diameter_mm > 20.0 {
        return Err(CamError::InvalidInput(
            "profile_tool_diameter_mm must be positive and at most 20 mm".to_string(),
        ));
    }
    let drill_diameter = effective_drill_diameter(plate, settings);
    if drill_diameter <= 0.0 {
        return Err(CamError::InvalidInput(
            "drill diameter must be positive".to_string(),
        ));
    }
    if (drill_diameter - plate.hole_diameter_mm).abs() > 0.01 {
        return Err(CamError::InvalidInput(format!(
            "drill diameter {drill_diameter} mm must match hole diameter {} mm within 0.01 mm",
            plate.hole_diameter_mm
        )));
    }
    if settings.feed_mm_min <= 0.0 || settings.plunge_mm_min <= 0.0 || settings.spindle_rpm <= 0.0 {
        return Err(CamError::InvalidInput(
            "feed, plunge, and spindle speed must be positive".to_string(),
        ));
    }
    let tool_radius = settings.profile_tool_diameter_mm / 2.0;
    if settings.stock_margin_mm <= 0.0 || settings.stock_margin_mm > tool_radius + 1e-9 {
        return Err(CamError::InvalidInput(
            "stock_margin_mm must be positive and no larger than the profile tool radius".to_string(),
        ));
    }
    if settings.max_depth_per_pass_mm <= 0.0 {
        return Err(CamError::InvalidInput(
            "max_depth_per_pass_mm must be positive".to_string(),
        ));
    }
    if settings.min_clearance_mm < 0.0 || settings.safe_z_mm <= settings.min_clearance_mm {
        return Err(CamError::InvalidInput(
            "safe_z_mm must be greater than a non-negative min_clearance_mm".to_string(),
        ));
    }
    if !(0.25..=5.0).contains(&settings.simulation_grid_mm) {
        return Err(CamError::InvalidInput(
            "simulation_grid_mm must be between 0.25 and 5 mm".to_string(),
        ));
    }
    Ok(())
}

fn effective_drill_diameter(plate: &PlateDimensions, settings: &CamSettings) -> f64 {
    settings
        .drill_diameter_mm
        .unwrap_or(plate.hole_diameter_mm)
}

fn hole_centers(plate: &PlateDimensions) -> [(f64, f64); 4] {
    let l = plate.length_mm;
    let w = plate.width_mm;
    let e = plate.hole_inset_mm;
    [(e, e), (l - e, e), (l - e, w - e), (e, w - e)]
}

/// Build the offset profile centre path. The original plate corner arcs have
/// centres at `(R,R)`, `(L-R,R)`, `(L-R,W-R)`, `(R,W-R)`. Offsetting outward by
/// the cutter radius keeps those centres and grows the arc radius to `R + r`.
fn build_offset_contour(plate: &PlateDimensions, tool_radius: f64) -> Vec<(f64, f64)> {
    let r = plate.corner_radius_mm;
    let radius = r + tool_radius;
    let centers = [
        (r, r, 180.0_f64),
        (plate.length_mm - r, r, 270.0_f64),
        (plate.length_mm - r, plate.width_mm - r, 0.0_f64),
        (r, plate.width_mm - r, 90.0_f64),
    ];
    let mut points = Vec::new();
    for (cx, cy, start_deg) in centers {
        for index in 0..=ARC_SEGMENTS_PER_QUARTER {
            let angle = (start_deg + 90.0 * index as f64 / ARC_SEGMENTS_PER_QUARTER as f64)
                .to_radians();
            points.push((cx + radius * angle.cos(), cy + radius * angle.sin()));
        }
    }
    if let Some(first) = points.first().copied() {
        points.push(first);
    }
    points
}

fn polyline_length(points: &[(f64, f64)]) -> f64 {
    points
        .windows(2)
        .map(|pair| ((pair[1].0 - pair[0].0).powi(2) + (pair[1].1 - pair[0].1).powi(2)).sqrt())
        .sum()
}

fn generate_gcode(plate: &PlateDimensions, settings: &CamSettings) -> String {
    let profile_radius = settings.profile_tool_diameter_mm / 2.0;
    let drill_diameter = effective_drill_diameter(plate, settings);
    let depth_mm = plate.thickness_mm + THROUGH_ALLOWANCE_MM;
    let stepdown = settings.max_depth_per_pass_mm.min(depth_mm);
    let pass_count = (depth_mm / stepdown).ceil().max(1.0) as usize;
    let safe_z = settings.safe_z_mm;
    let approach_z = safe_z.min(1.0);
    let contour = build_offset_contour(plate, profile_radius);
    let centers = hole_centers(plate);
    let margin = settings.stock_margin_mm;

    let mut g = String::new();
    let _ = writeln!(g, "%");
    let _ = writeln!(
        g,
        "(AEROFORGE LOOP CAM {}; 2.5-D STARTING PLAN - VERIFY POST AND SETUP BEFORE CUTTING)",
        CAM_GENERATOR_VERSION
    );
    let _ = writeln!(g, "(UNITS: mm)");
    let _ = writeln!(
        g,
        "(PLATE: L={} W={} T={} R={} D={} E={})",
        fmt3(plate.length_mm),
        fmt3(plate.width_mm),
        fmt3(plate.thickness_mm),
        fmt3(plate.corner_radius_mm),
        fmt3(plate.hole_diameter_mm),
        fmt3(plate.hole_inset_mm)
    );
    let _ = writeln!(
        g,
        "(STOCK: X[{}..{}] Y[{}..{}] Z[{}..0])",
        fmt3(-margin),
        fmt3(plate.length_mm + margin),
        fmt3(-margin),
        fmt3(plate.width_mm + margin),
        fmt3(-plate.thickness_mm)
    );
    let _ = writeln!(g, "G21");
    let _ = writeln!(g, "G90");
    let _ = writeln!(g, "G94");
    let _ = writeln!(g, "G17");
    let _ = writeln!(g, "G0 Z{}", fmt3(safe_z));

    // Drill first. The plate is still attached to the stock while drilling.
    let _ = writeln!(g, "T2 M6");
    let _ = writeln!(g, "S{:.0} M3", settings.spindle_rpm);
    let _ = writeln!(g, "(OP: drill_holes)");
    for (x, y) in centers {
        let _ = writeln!(g, "G0 Z{}", fmt3(safe_z));
        let _ = writeln!(g, "G0 X{} Y{}", fmt3(x), fmt3(y));
        let _ = writeln!(g, "G0 Z{}", fmt3(approach_z));
        let _ = writeln!(
            g,
            "G1 Z{} F{}",
            fmt3(-depth_mm),
            fmt3(settings.plunge_mm_min)
        );
        let _ = writeln!(g, "G0 Z{}", fmt3(safe_z));
    }
    let _ = writeln!(g, "M5");

    // Profile the outer rounded rectangle. The centre path is offset outward by
    // the cutter radius, so the cutter edge is tangent to the finished outline.
    let _ = writeln!(g, "G0 Z{}", fmt3(safe_z));
    let _ = writeln!(g, "T1 M6");
    let _ = writeln!(g, "S{:.0} M3", settings.spindle_rpm);
    let _ = writeln!(g, "(OP: profile_outer)");
    let start_x = contour[0].0;
    let start_y = contour[0].1;
    for pass_index in 1..=pass_count {
        let pass_depth = depth_mm.min(pass_index as f64 * stepdown);
        let z = -pass_depth;
        let _ = writeln!(g, "G0 Z{}", fmt3(safe_z));
        let _ = writeln!(g, "G0 X{} Y{}", fmt3(start_x), fmt3(start_y));
        let _ = writeln!(
            g,
            "G1 Z{} F{}",
            fmt3(z),
            fmt3(settings.plunge_mm_min)
        );
        for (x, y) in contour.iter().skip(1) {
            let _ = writeln!(
                g,
                "G1 X{} Y{} F{}",
                fmt3(*x),
                fmt3(*y),
                fmt3(settings.feed_mm_min)
            );
        }
        let _ = writeln!(g, "G0 Z{}", fmt3(safe_z));
    }
    let _ = writeln!(g, "M5");
    let _ = writeln!(g, "G0 Z{}", fmt3(safe_z));
    let _ = writeln!(
        g,
        "(DRILL_DIAMETER_MM={} PROFILE_TOOL_DIAMETER_MM={} PASSES={})",
        fmt3(drill_diameter),
        fmt3(settings.profile_tool_diameter_mm),
        pass_count
    );
    let _ = writeln!(g, "M30");
    let _ = writeln!(g, "%");
    g
}

fn gcode_markers_ok(gcode: &str) -> bool {
    let nonempty: Vec<&str> = gcode
        .lines()
        .map(str::trim)
        .filter(|line| !line.is_empty())
        .collect();
    let Some(first) = nonempty.first() else {
        return false;
    };
    let Some(last) = nonempty.last() else {
        return false;
    };
    if *first != "%" || *last != "%" {
        return false;
    }
    nonempty.iter().any(|line| {
        let upper = line.trim().to_ascii_uppercase();
        upper.starts_with("M30") || upper == "M2" || upper.starts_with("M2 ") || upper.starts_with("M02")
    })
}

fn strip_comments(line: &str) -> String {
    let mut output = String::new();
    let mut depth = 0_usize;
    for ch in line.chars() {
        match ch {
            '(' => depth += 1,
            ')' => depth = depth.saturating_sub(1),
            ';' if depth == 0 => break,
            _ if depth == 0 => output.push(ch),
            _ => {}
        }
    }
    output
}

fn parse_words(block: &str) -> Result<Vec<(char, f64)>, String> {
    let chars: Vec<char> = block.chars().collect();
    let mut words = Vec::new();
    let mut index = 0_usize;
    while index < chars.len() {
        while index < chars.len() && chars[index].is_whitespace() {
            index += 1;
        }
        if index >= chars.len() {
            break;
        }
        let letter = chars[index].to_ascii_uppercase();
        if !letter.is_ascii_alphabetic() {
            return Err(format!("expected a word letter, found '{}'", chars[index]));
        }
        index += 1;
        while index < chars.len() && chars[index].is_whitespace() {
            index += 1;
        }
        let start = index;
        if index < chars.len() && (chars[index] == '+' || chars[index] == '-') {
            index += 1;
        }
        let mut saw_digit = false;
        while index < chars.len() && (chars[index].is_ascii_digit() || chars[index] == '.') {
            if chars[index].is_ascii_digit() {
                saw_digit = true;
            }
            index += 1;
        }
        if !saw_digit {
            return Err(format!("word {letter} has no number"));
        }
        let text: String = chars[start..index].iter().collect();
        let value: f64 = text
            .parse()
            .map_err(|_| format!("word {letter} has invalid number '{text}'"))?;
        if !value.is_finite() {
            return Err(format!("word {letter} has non-finite number"));
        }
        words.push((letter, value));
    }
    Ok(words)
}

fn inside_rounded_rect(x: f64, y: f64, xmin: f64, ymin: f64, xmax: f64, ymax: f64, radius: f64) -> bool {
    if x < xmin || x > xmax || y < ymin || y > ymax {
        return false;
    }
    let radius = radius.max(0.0).min((xmax - xmin) / 2.0).min((ymax - ymin) / 2.0);
    let cx = x.clamp(xmin + radius, xmax - radius);
    let cy = y.clamp(ymin + radius, ymax - radius);
    let dx = x - cx;
    let dy = y - cy;
    dx * dx + dy * dy <= radius * radius + 1e-9
}

fn round3(value: f64) -> f64 {
    let rounded = (value * 1000.0).round() / 1000.0;
    if rounded == 0.0 {
        0.0
    } else {
        rounded
    }
}

fn fmt3(value: f64) -> String {
    format!("{:.3}", round3(value))
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::time::Instant;

    fn plate_01() -> PlateDimensions {
        PlateDimensions {
            length_mm: 120.0,
            width_mm: 80.0,
            thickness_mm: 6.0,
            corner_radius_mm: 4.0,
            hole_diameter_mm: 8.0,
            hole_inset_mm: 12.0,
            hole_count: 4,
        }
    }

    fn plate_02() -> PlateDimensions {
        PlateDimensions {
            length_mm: 100.0,
            width_mm: 60.0,
            thickness_mm: 3.0,
            corner_radius_mm: 3.0,
            hole_diameter_mm: 6.0,
            hole_inset_mm: 10.0,
            hole_count: 4,
        }
    }

    fn plate_08() -> PlateDimensions {
        PlateDimensions {
            length_mm: 300.0,
            width_mm: 200.0,
            thickness_mm: 12.0,
            corner_radius_mm: 10.0,
            hole_diameter_mm: 12.0,
            hole_inset_mm: 24.0,
            hole_count: 4,
        }
    }

    fn zero_fillet_plate() -> PlateDimensions {
        PlateDimensions {
            length_mm: 90.0,
            width_mm: 50.0,
            thickness_mm: 5.0,
            corner_radius_mm: 0.0,
            hole_diameter_mm: 6.0,
            hole_inset_mm: 10.0,
            hole_count: 4,
        }
    }

    #[test]
    fn good_plan_passes_for_gate0_plates() {
        for (name, plate) in [
            ("plate-01", plate_01()),
            ("plate-02", plate_02()),
            ("plate-08", plate_08()),
            ("zero-fillet", zero_fillet_plate()),
        ] {
            let settings = CamSettings::default();
            let started = Instant::now();
            let artifacts = plan_plate_cam(&plate, &settings)
                .unwrap_or_else(|error| panic!("{name}: {error}"));
            let elapsed = started.elapsed();
            println!("{name}: plan+simulation took {elapsed:?}");
            assert!(artifacts.passed, "{name}: {:?}", artifacts.violations);
            assert_eq!(artifacts.operations, 2);
            assert_eq!(artifacts.tools, 2);
            assert!(artifacts.violations.is_empty());
            assert!(artifacts.gcode.starts_with("%\n"));
            assert!(artifacts.gcode.trim_end().ends_with("M30\n%"));
            assert!(artifacts.gcode.contains("G21"));
            assert!(artifacts.gcode.contains("G90"));
            assert!(artifacts.gcode.contains("G94"));
            assert!(artifacts.gcode.contains("T2 M6"));
            assert!(artifacts.gcode.contains("T1 M6"));
            assert!(artifacts.estimated_cut_length_mm > 0.0);
            assert!(elapsed.as_secs_f64() < 5.0, "{name} took {elapsed:?}");

            let plan = artifacts.plan.as_object().unwrap();
            assert_eq!(plan["schema"], CAM_PLAN_SCHEMA);
            assert_eq!(plan["passed"], true);
            let checks = plan["checks"].as_object().unwrap();
            assert!(checks.values().all(|value| value == true));
            let simulation = artifacts.simulation.as_object().unwrap();
            assert_eq!(simulation["schema"], STOCK_SIMULATION_SCHEMA);
            assert_eq!(simulation["passed"], true);
            assert_eq!(plan["review"]["human_review_required"], true);
            assert_eq!(plan["review"]["human_review_status"], "pending");
            assert_eq!(plan["review"]["cut_authorized"], false);
            assert_eq!(simulation["review"]["human_review_required"], true);
            assert_eq!(simulation["review"]["human_review_status"], "pending");
            assert_eq!(simulation["review"]["cut_authorized"], false);
            assert!(simulation["overcut_cells"].as_u64().unwrap() == 0);
            assert!(simulation["uncut_hole_cells"].as_u64().unwrap() == 0);
            assert!(
                simulation["extra_stock_cells_remaining"]
                    .as_u64()
                    .unwrap()
                    == 0
            );
            assert!(simulation["target_solid_cells"].as_u64().unwrap() > 0);
            assert!(simulation["hole_cells"].as_u64().unwrap() > 0);
            assert!(simulation["extra_stock_cells"].as_u64().unwrap() > 0);
        }
    }

    #[test]
    fn plan_is_deterministic() {
        let plate = plate_01();
        let settings = CamSettings::default();
        let first = plan_plate_cam(&plate, &settings).unwrap();
        let second = plan_plate_cam(&plate, &settings).unwrap();
        assert_eq!(first.gcode, second.gcode);
        assert_eq!(first.plan, second.plan);
        assert_eq!(first.simulation, second.simulation);
        assert_eq!(first.estimated_cut_length_mm, second.estimated_cut_length_mm);
    }

    #[test]
    fn smaller_stock_margin_still_clears_when_tool_reaches_edge() {
        let plate = plate_01();
        for margin in [2.5_f64, 1.0] {
            let mut settings = CamSettings::default();
            settings.stock_margin_mm = margin;
            let artifacts = plan_plate_cam(&plate, &settings)
                .unwrap_or_else(|error| panic!("margin {margin}: {error}"));
            assert!(artifacts.passed, "margin {margin}: {:?}", artifacts.violations);
        }
    }

    #[test]
    fn invalid_inputs_are_rejected() {
        let plate = plate_01();
        let good = CamSettings::default();

        let mut bad = plate.clone();
        bad.hole_count = 3;
        assert!(matches!(plan_plate_cam(&bad, &good), Err(CamError::InvalidInput(_))));

        let mut bad = plate.clone();
        bad.length_mm = f64::NAN;
        assert!(matches!(plan_plate_cam(&bad, &good), Err(CamError::InvalidInput(_))));

        let mut settings = good.clone();
        settings.drill_diameter_mm = Some(8.5);
        assert!(matches!(plan_plate_cam(&plate, &settings), Err(CamError::InvalidInput(_))));

        let mut settings = good.clone();
        settings.drill_diameter_mm = Some(8.0);
        assert!(plan_plate_cam(&plate, &settings).is_ok());

        let mut settings = good.clone();
        settings.stock_margin_mm = 3.5;
        assert!(matches!(plan_plate_cam(&plate, &settings), Err(CamError::InvalidInput(_))));

        let mut settings = good.clone();
        settings.stock_margin_mm = 0.0;
        assert!(matches!(plan_plate_cam(&plate, &settings), Err(CamError::InvalidInput(_))));

        let mut settings = good.clone();
        settings.simulation_grid_mm = 0.1;
        assert!(matches!(plan_plate_cam(&plate, &settings), Err(CamError::InvalidInput(_))));

        let mut settings = good.clone();
        settings.feed_mm_min = f64::INFINITY;
        assert!(matches!(plan_plate_cam(&plate, &settings), Err(CamError::InvalidInput(_))));

        let mut settings = good.clone();
        settings.profile_tool_diameter_mm = 0.0;
        assert!(matches!(plan_plate_cam(&plate, &settings), Err(CamError::InvalidInput(_))));

        let mut settings = good.clone();
        settings.profile_tool_diameter_mm = 21.0;
        assert!(matches!(plan_plate_cam(&plate, &settings), Err(CamError::InvalidInput(_))));

        let mut settings = good.clone();
        settings.safe_z_mm = 2.0;
        settings.min_clearance_mm = 2.0;
        assert!(matches!(plan_plate_cam(&plate, &settings), Err(CamError::InvalidInput(_))));

        let mut settings = good.clone();
        settings.max_depth_per_pass_mm = 0.0;
        assert!(matches!(plan_plate_cam(&plate, &settings), Err(CamError::InvalidInput(_))));
    }

    #[test]
    fn injected_ramp_through_plate_is_rejected_as_collision() {
        let plate = plate_01();
        let settings = CamSettings::default();
        let unsafe_gcode = "\
%
(INJECTED UNSAFE RAMP TEST)
G21
G90
G94
G17
G0 Z5.000
T1 M6
S12000 M3
G0 X20.000 Y40.000
G1 Z-6.000 F150.000
G1 X100.000 Y40.000 Z0.000 F600.000
G0 Z5.000
M5
M30
%
";
        let report = simulate_gcode(&plate, &settings, unsafe_gcode).unwrap();
        assert!(!report.passed);
        assert!(!report.checks.collision_free);
        assert!(report.overcut_cells > 0);
        assert!(report.violations.iter().any(|v| v.starts_with("collision_free:")));
        assert!(!report.checks.holes_cleared);
        assert!(!report.checks.stock_cleared);
    }

    #[test]
    fn unsafe_ramp_without_spindle_or_feed_still_reports_collision() {
        let plate = plate_01();
        let settings = CamSettings::default();
        let unsafe_gcode = "\
%
G21
G90
G94
G54
G0 Z5
G0 X20 Y40
G1 Z-6
G1 X100 Y40 Z0
G0 Z5
M30
%
";
        let report = simulate_gcode(&plate, &settings, unsafe_gcode).unwrap();
        assert!(!report.passed);
        assert!(!report.checks.gcode_syntax);
        assert!(!report.checks.collision_free);
        assert!(report.overcut_cells > 0);
        assert!(report.violations.iter().any(|v| v.starts_with("collision_free:")));
    }

    #[test]
    fn rapid_move_over_part_fails_clearance() {
        let plate = plate_01();
        let settings = CamSettings::default();
        let unsafe_gcode = "\
%
G21
G90
G94
G17
G0 X10.000 Y10.000
M30
%
";
        let report = simulate_gcode(&plate, &settings, unsafe_gcode).unwrap();
        assert!(!report.passed);
        assert!(!report.checks.rapid_clearance);
        assert!(report.violations.iter().any(|v| v.starts_with("rapid_clearance:")));
    }

    #[test]
    fn malformed_gcode_and_missing_markers_fail_closed() {
        let plate = plate_01();
        let settings = CamSettings::default();
        let malformed = "G21\nG0 Z5\nG99 X1\nM30\n";
        assert!(simulate_gcode(&plate, &settings, malformed).is_err());

        let no_feed = "%\nG21\nG90\nG94\nG0 Z5\nG1 X10 Y10 Z-1\nM30\n%";
        let report = simulate_gcode(&plate, &settings, no_feed).unwrap();
        assert!(!report.passed);
        assert!(!report.checks.gcode_syntax);

        let no_markers = "\
G21
G90
G94
G17
G0 Z5
T2 M6
S12000 M3
G0 X12 Y12
G1 Z-6.5 F150
G0 Z5
M5
M30
";
        let report = simulate_gcode(&plate, &settings, no_markers).unwrap();
        assert!(!report.passed);
        assert!(!report.checks.gcode_markers);
    }

    #[test]
    fn arc_mode_can_be_simulated() {
        // A tiny G3 arc in the air, away from the plate stock, still parses and
        // leaves the stock uncut. The marker check passes; stock checks fail.
        let plate = plate_01();
        let settings = CamSettings::default();
        let gcode = "\
%
G21
G90
G94
G17
G0 Z5
T1 M6
S12000 M3
G0 X200 Y200
G3 X210 Y200 I5 J0 F300
G0 Z5
M5
M30
%
";
        let report = simulate_gcode(&plate, &settings, gcode).unwrap();
        assert!(report.checks.gcode_syntax);
        assert!(report.cutting_moves == 1);
        assert!(!report.passed); // the arc is outside the stock and no stock is cleared
        assert!(!report.checks.cutting_moves_within_stock);
    }
}
