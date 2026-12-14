// SPDX-License-Identifier: LGPL-2.1-or-later
//! JSBSim's `tests/TestThrusterReset.py` on the vendored aircraft: a reset
//! puts the thrusters back where they started (the F450's brushless
//! motors, whose engine has no `ResetToIC` of its own, stop their
//! propellers; the c310's constant-speed propeller gets its blade angle
//! back; the ah1s's rotors, the tail one slaved to the main one, stop with
//! their transmission), and the run after the reset repeats the run before
//! it exactly.

use std::path::Path;

use jsbsim::Fdm;
use jsbsim::FileResolver;

#[cfg(test)]
const STATE: [&str; 12] = [
    "position/lat-geod-rad",
    "position/long-gc-rad",
    "position/h-sl-ft",
    "attitude/phi-rad",
    "attitude/theta-rad",
    "attitude/psi-rad",
    "velocities/u-fps",
    "velocities/v-fps",
    "velocities/w-fps",
    "velocities/p-rad_sec",
    "velocities/q-rad_sec",
    "velocities/r-rad_sec",
];

#[cfg(test)]
fn outputs(fdm: &mut Fdm, names: &[&str]) -> Vec<f64> {
    names.iter().map(|p| fdm.get_property(p).unwrap()).collect()
}

/// `steps` frames, each after setting `inputs`, which a reset zeroes.
#[cfg(test)]
fn run_steps(fdm: &mut Fdm, inputs: &[(&str, f64)], names: &[&str], steps: usize) -> Vec<Vec<f64>> {
    (0..steps)
        .map(|_| {
            for &(name, value) in inputs {
                fdm.set_property(name, value).unwrap();
            }
            fdm.run().unwrap();
            outputs(fdm, names)
        })
        .collect()
}

#[cfg(test)]
const ADAMS_BASHFORTH2: f64 = 3.0;

/// `check_reset`: the thrusters leave their initial state, the reset
/// restores it, and the run repeats; the outputs at the reset.
#[cfg(test)]
fn check_reset(
    aircraft: &str,
    ic: &str,
    inputs: &[(&str, f64)],
    thruster: &[&str],
    steps: usize,
    method: Option<f64>,
) -> Vec<f64> {
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../oracle/inputs");
    let resolver = FileResolver::new(&root);
    let mut fdm = Fdm::new().unwrap();
    if let Some(m) = method {
        fdm.set_property("simulation/integrator/rate/rotational", m)
            .unwrap();
    }
    fdm.load_model(&resolver, "aircraft", aircraft).unwrap();
    fdm.load_initial_conditions(&resolver, &format!("aircraft/{aircraft}"), ic)
        .unwrap();
    fdm.run_ic().unwrap();
    let names: Vec<&str> = thruster.iter().chain(&STATE).copied().collect();
    let initial = outputs(&mut fdm, &names);
    let reference = run_steps(&mut fdm, inputs, &names, steps);
    for (name, value) in thruster.iter().zip(&initial) {
        assert_ne!(fdm.get_property(name).unwrap(), *value, "{name}");
    }
    fdm.reset_to_initial_conditions(jsbsim::ResetMask::empty())
        .unwrap();
    if let Some(m) = method {
        fdm.set_property("simulation/integrator/rate/rotational", m)
            .unwrap();
    }
    let at_reset = outputs(&mut fdm, &names);
    assert_eq!(at_reset, initial);
    let again = run_steps(&mut fdm, inputs, &names, steps);
    for (step, (state, reference)) in again.iter().zip(&reference).enumerate() {
        assert_eq!(state, reference, "step {step}");
    }
    at_reset
}

#[test]
fn a_reset_stops_the_brushless_motors_propellers_and_the_run_repeats() {
    let rpm = [
        "propulsion/engine[0]/propeller-rpm",
        "propulsion/engine[1]/propeller-rpm",
        "propulsion/engine[2]/propeller-rpm",
        "propulsion/engine[3]/propeller-rpm",
    ];
    let at_reset = check_reset(
        "F450",
        "initGrnd",
        &[("fcs/throttle-cmd-norm", 0.6)],
        &rpm,
        240,
        None,
    );
    assert_eq!(at_reset[..4], [0.0; 4]);
}

#[test]
fn a_reset_restores_the_blade_angle_and_the_run_repeats() {
    let inputs = [
        ("propulsion/magneto_cmd", 3.0),
        ("propulsion/starter_cmd", 1.0),
        ("fcs/mixture-cmd-norm[0]", 1.0),
        ("fcs/throttle-cmd-norm[0]", 1.0),
        ("fcs/advance-cmd-norm[0]", 0.5),
    ];
    for method in [None, Some(ADAMS_BASHFORTH2)] {
        check_reset(
            "c310",
            "reset00",
            &inputs,
            &["propulsion/engine[0]/blade-angle"],
            600,
            method,
        );
    }
}

#[test]
fn a_reset_stops_the_rotors_and_their_transmission_and_the_run_repeats() {
    check_reset(
        "ah1s",
        "reset00",
        &[("fcs/rpm-governor-active-norm", 1.0)],
        &[
            "propulsion/engine[0]/rotor-rpm",
            "propulsion/engine[0]/engine-rpm",
            "propulsion/engine[1]/rotor-rpm",
        ],
        600,
        None,
    );
}
