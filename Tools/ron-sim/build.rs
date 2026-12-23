use std::{env, process::Command};
fn main() {
    println!("cargo:rustc-check-cfg=cfg(ron_hil)");
    println!("cargo:rustc-cfg=ron_hil");
    println!("cargo:rerun-if-changed=plant.c");
    println!("cargo:rerun-if-env-changed=MUJOCO_DIR");
    let dir = env::var("MUJOCO_DIR").expect("Set MUJOCO_DIR");
    let out = env::var("OUT_DIR").unwrap();
    let driver = "../../src/drivers/actuators/odrive_can";
    for file in [
        "VirtualDrive.hpp",
        "Odometry.hpp",
        "CANSimple.hpp",
        "DriveDiagnostics.hpp",
        "BalanceGate.hpp",
    ] {
        println!("cargo:rerun-if-changed={driver}/{file}");
    }
    println!("cargo:rerun-if-changed=virtual.cpp");
    assert!(
        Command::new("c++")
            .args([
                "-std=c++17",
                "-fPIC",
                "-O2",
                "-Wall",
                "-Werror",
                "-I",
                driver,
                "-c",
                "virtual.cpp",
                "-o",
                &format!("{out}/virtual.o")
            ])
            .status()
            .unwrap()
            .success()
    );
    assert!(
        Command::new("cc")
            .args([
                "-O2",
                "-Werror",
                "-Wall",
                "-fPIC",
                "-c",
                "plant.c",
                "-o",
                &format!("{out}/plant.o"),
                &format!("-I{dir}/include")
            ])
            .status()
            .unwrap()
            .success()
    );
    assert!(
        Command::new("ar")
            .args([
                "crs",
                &format!("{out}/libplant.a"),
                &format!("{out}/virtual.o"),
                &format!("{out}/plant.o")
            ])
            .status()
            .unwrap()
            .success()
    );
    println!("cargo:rustc-link-search=native={out}");
    println!("cargo:rustc-link-lib=static=plant");
    println!("cargo:rustc-link-arg={dir}/libmujoco.so.4.2.0");
    println!("cargo:rustc-link-arg=-Wl,-rpath,{dir}");
}
