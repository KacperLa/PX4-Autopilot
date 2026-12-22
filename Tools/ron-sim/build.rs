use std::{env, process::Command};
fn main() {
    println!("cargo:rustc-check-cfg=cfg(ron_hil)");
    println!("cargo:rustc-cfg=ron_hil");
    println!("cargo:rerun-if-changed=plant.c");
    println!("cargo:rerun-if-env-changed=MUJOCO_DIR");
    let dir = env::var("MUJOCO_DIR").expect("Set MUJOCO_DIR");
    let out = env::var("OUT_DIR").unwrap();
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
