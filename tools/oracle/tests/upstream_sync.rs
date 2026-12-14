// SPDX-License-Identifier: LGPL-2.1-or-later
//! Ported upstream regression tests from JSBSim commits since v1.3.3:
//! `TestGustReset.py` (with `ADAMS_BASHFORTH2`), `TestTurbulenceWindAxes.py`,
//! and `TestC310WingLeveler.py`.

use std::path::{Path, PathBuf};

use jsbsim::{Fdm, FileResolver, ResetMask};

#[cfg(test)]
const ADAMS_BASHFORTH2: f64 = 3.0;

#[cfg(test)]
fn inputs() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../../oracle/inputs")
}

#[cfg(test)]
fn gust_reset_trace(fdm: &mut Fdm) -> Vec<Vec<f64>> {
    let props = [
        "atmosphere/total-wind-north-fps",
        "atmosphere/total-wind-east-fps",
        "atmosphere/total-wind-down-fps",
        "fcs/attitude/sensor/phi-rad",
        "attitude/phi-rad",
        "attitude/theta-rad",
        "position/h-sl-ft",
        "velocities/vc-kts",
    ];
    let mut trace = Vec::new();
    while fdm.sim_time() < 15.5 {
        assert!(fdm.run().unwrap());
        trace.push(props.iter().map(|p| fdm.get_property(p).unwrap()).collect());
    }
    trace
}

#[test]
fn gust_reset_repeats_under_default_and_adams_bashforth2() {
    let resolver = FileResolver::new(inputs());
    let default_method = Fdm::new()
        .unwrap()
        .get_property("simulation/integrator/rate/rotational")
        .unwrap();
    for method in [default_method, ADAMS_BASHFORTH2] {
        let mut fdm = Fdm::new().unwrap();
        fdm.load_script(&resolver, "scripts/c172_cruise_8K.xml")
            .unwrap();
        fdm.set_property("simulation/randomseed", 0.0).unwrap();
        fdm.set_property("simulation/integrator/rate/rotational", method)
            .unwrap();
        fdm.run_ic().unwrap();
        let first = gust_reset_trace(&mut fdm);

        fdm.set_property("simulation/randomseed", 0.0).unwrap();
        fdm.reset_to_initial_conditions(ResetMask::empty()).unwrap();
        fdm.set_property("simulation/integrator/rate/rotational", method)
            .unwrap();
        let second = gust_reset_trace(&mut fdm);

        assert_eq!(first.len(), second.len());
        for (step, (a, b)) in first.iter().zip(&second).enumerate() {
            for (col, (&x, &y)) in a.iter().zip(b).enumerate() {
                assert!(
                    (x - y).abs() <= 1e-8,
                    "method {method} step {step} col {col}: {x} vs {y}"
                );
            }
        }
    }
}

#[cfg(test)]
fn fly_in_wind(turb_type: f64, toward_deg: f64, north_fps: f64, east_fps: f64) -> Vec<[f64; 6]> {
    let resolver = FileResolver::new(inputs());
    let mut fdm = Fdm::new().unwrap();
    fdm.load_model(&resolver, "aircraft", "ball").unwrap();
    fdm.set_property("ic/h-agl-ft", 500.0).unwrap();
    fdm.set_property("ic/psi-true-deg", toward_deg).unwrap();
    fdm.run_ic().unwrap();
    fdm.set_property("forces/hold-down", 1.0).unwrap();

    fdm.set_property("atmosphere/randomseed", 7.0).unwrap();
    fdm.set_property("atmosphere/turbulence/milspec/severity", 6.0)
        .unwrap();
    fdm.set_property(
        "atmosphere/turbulence/milspec/windspeed_at_20ft_AGL-fps",
        33.0,
    )
    .unwrap();
    fdm.set_property("atmosphere/turb-type", turb_type).unwrap();
    fdm.set_property("atmosphere/wind-north-fps", north_fps)
        .unwrap();
    fdm.set_property("atmosphere/wind-east-fps", east_fps)
        .unwrap();

    let (sin_h, cos_h) = libm::sincos(toward_deg.to_radians());
    let mut trace = Vec::with_capacity(120);
    for _ in 0..120 {
        assert!(fdm.run().unwrap());
        let north = fdm.get_property("atmosphere/turb-north-fps").unwrap();
        let east = fdm.get_property("atmosphere/turb-east-fps").unwrap();
        trace.push([
            north * cos_h + east * sin_h,
            -north * sin_h + east * cos_h,
            fdm.get_property("atmosphere/turb-down-fps").unwrap(),
            fdm.get_property("atmosphere/p-turb-rad_sec").unwrap(),
            fdm.get_property("atmosphere/q-turb-rad_sec").unwrap(),
            fdm.get_property("atmosphere/r-turb-rad_sec").unwrap(),
        ]);
    }
    trace
}

#[cfg(test)]
fn assert_same_wind_trace(trace: &[[f64; 6]], expected: &[[f64; 6]]) {
    for axis in 0..6 {
        assert!(
            expected.iter().any(|s| s[axis] != 0.0),
            "no turbulence on axis {axis}"
        );
    }
    for (step, (sample, exp)) in trace.iter().zip(expected).enumerate() {
        for (axis, (&val, &want)) in sample.iter().zip(exp).enumerate() {
            assert!(
                (val - want).abs() <= 1e-9,
                "step {step} axis {axis}: {val} vs {want}"
            );
        }
    }
}

#[test]
fn turbulence_follows_the_wind_for_milspec_and_tustin() {
    for turb_type in [3.0, 4.0] {
        let toward_north = fly_in_wind(turb_type, 0.0, 33.0, 0.0);
        for toward_deg in [45.0_f64, 225.0_f64] {
            let (sin_h, cos_h) = libm::sincos(toward_deg.to_radians());
            let trace = fly_in_wind(turb_type, toward_deg, 33.0 * cos_h, 33.0 * sin_h);
            assert_same_wind_trace(&trace, &toward_north);
        }
    }
    let toward_north = fly_in_wind(3.0, 0.0, 33.0, 0.0);
    let east = fly_in_wind(3.0, 90.0, 0.0, 33.0);
    assert_same_wind_trace(&east, &toward_north);
}

#[test]
fn c310_wing_leveler_levels_in_both_directions() {
    let resolver = FileResolver::new(inputs());
    for bank in [-25.0, 25.0] {
        let mut fdm = Fdm::new().unwrap();
        fdm.load_model(&resolver, "aircraft", "c310").unwrap();
        fdm.load_initial_conditions(&resolver, "aircraft/c310", "reset00")
            .unwrap();
        fdm.set_property("ic/h-sl-ft", 5000.0).unwrap();
        fdm.set_property("ic/vc-kts", 150.0).unwrap();
        fdm.set_property("ic/phi-deg", bank).unwrap();
        fdm.run_ic().unwrap();
        fdm.set_property("ap/attitude_hold", 1.0).unwrap();
        assert!(fdm.run().unwrap());
        let cmd = fdm.get_property("ap/aileron_cmd").unwrap();
        assert!(bank * cmd < 0.0, "bank={bank}, cmd={cmd}");
        while fdm.sim_time() < 2.0 {
            assert!(fdm.run().unwrap());
        }
        let phi = fdm.get_property("attitude/phi-deg").unwrap();
        assert!(phi.abs() < bank.abs(), "bank={bank}, phi={phi}");
    }
}
