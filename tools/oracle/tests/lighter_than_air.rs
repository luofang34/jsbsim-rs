// SPDX-License-Identifier: LGPL-2.1-or-later
//! JSBSim's `tests/CheckMomentsUpdate.py` on the weather balloon: the
//! hydrogen's weight moves the CG, and the buoyancy's moment follows a
//! moved point mass in the very next frame. The upstream test also reads
//! the moment back from an output CSV file, which the core does not write.

use std::path::{Path, PathBuf};

use jsbsim::{Fdm, FileResolver, MemoryResolver, Resolver};

/// `mol2lbs`: the weight of one mole of hydrogen, lbs (`FGGasCell.h`).
#[cfg(test)]
const MOL2LBS: f64 = 2.01588 * 0.06852168 / 1000.0 * 32.174049;

#[cfg(test)]
fn inputs() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../../oracle/inputs")
}

#[cfg(test)]
fn get(fdm: &mut Fdm, path: &str) -> f64 {
    fdm.get_property(path).unwrap()
}

/// `CheckCGPosition`: the CG is the radiosonde's share of the weight
/// times its location, the balloon and the gas sitting at the origin.
#[cfg(test)]
fn check_cg_position(fdm: &mut Fdm) {
    let weight = get(fdm, "inertia/weight-lbs");
    let empty_weight = get(fdm, "inertia/empty-weight-lbs");
    let contents = get(fdm, "buoyant_forces/gas-cell/contents-mol");
    let radiosonde = weight - empty_weight - contents * MOL2LBS;
    for axis in ["x", "y", "z"] {
        let cg = get(fdm, &format!("inertia/cg-{axis}-in"));
        let location = get(
            fdm,
            &format!("inertia/pointmass-location-{}-inches", axis.to_uppercase()),
        );
        let expected = location * radiosonde / weight;
        assert!((cg - expected).abs() < 1e-7, "{axis}: {cg} vs {expected}");
    }
}

#[test]
fn the_buoyancy_moment_follows_a_moved_point_mass() {
    let mut fdm = Fdm::new().unwrap();
    fdm.load_script(&FileResolver::new(inputs()), "scripts/weather-balloon.xml")
        .unwrap();
    fdm.run_ic().unwrap();
    check_cg_position(&mut fdm);
    let dt = get(&mut fdm, "simulation/dt");
    while fdm.run().unwrap() {
        if get(&mut fdm, "simulation/sim-time-sec") > 1.0 - 2.0 * dt {
            break;
        }
    }
    check_cg_position(&mut fdm);
    fdm.set_property("inertia/pointmass-location-X-inches", 5.0)
        .unwrap();
    fdm.run().unwrap();
    check_cg_position(&mut fdm);
    let fbx = get(&mut fdm, "forces/fbx-buoyancy-lbs");
    let fbz = get(&mut fdm, "forces/fbz-buoyancy-lbs");
    let cgx = get(&mut fdm, "inertia/cg-x-in") / 12.0;
    let cgz = get(&mut fdm, "inertia/cg-z-in") / 12.0;
    let mby = get(&mut fdm, "moments/m-buoyancy-lbsft");
    assert!(
        (fbx * cgz - fbz * cgx - mby).abs() < 1e-7,
        "Fbx*CGz-Fbz*CGx = {} and Mby = {mby} do not match",
        fbx * cgz - fbz * cgx
    );
    fdm.run().unwrap();
    check_cg_position(&mut fdm);
}

#[test]
fn air_cell_weighs_the_air_it_displaces() {
    let inputs = inputs();
    let balloon_xml =
        std::fs::read_to_string(inputs.join("aircraft/weather-balloon/weather-balloon.xml"))
            .unwrap()
            .replace("type=\"HYDROGEN\"", "type=\"AIR\"");
    let mut mem = MemoryResolver::new();
    mem.insert("aircraft/weather-balloon/weather-balloon.xml", balloon_xml);
    for rel in [
        "scripts/weather-balloon.xml",
        "aircraft/weather-balloon/reset10.xml",
    ] {
        mem.insert(rel, std::fs::read_to_string(inputs.join(rel)).unwrap());
    }
    let resolver: &dyn Resolver = &mem;
    let mut fdm = Fdm::new().unwrap();
    fdm.load_script(resolver, "scripts/weather-balloon.xml")
        .unwrap();
    fdm.run_ic().unwrap();
    fdm.run().unwrap();

    let gas_weight = get(&mut fdm, "inertia/weight-lbs")
        - get(&mut fdm, "inertia/empty-weight-lbs")
        - get(&mut fdm, "inertia/pointmass-weight-lbs");
    let gas_mass =
        gas_weight * get(&mut fdm, "inertia/mass-slugs") / get(&mut fdm, "inertia/weight-lbs");
    let density_ratio = (get(&mut fdm, "buoyant_forces/gas-cell/pressure-psf")
        / get(&mut fdm, "atmosphere/P-psf"))
        * (get(&mut fdm, "atmosphere/T-R") / get(&mut fdm, "buoyant_forces/gas-cell/temp-R"));
    let displaced_mass = get(&mut fdm, "buoyant_forces/gas-cell/volume-ft3")
        * get(&mut fdm, "atmosphere/rho-slugs_ft3")
        * density_ratio;

    assert!(
        (gas_mass / displaced_mass - 1.0).abs() < 1e-4,
        "gas_mass={gas_mass}, displaced_mass={displaced_mass}"
    );
}
