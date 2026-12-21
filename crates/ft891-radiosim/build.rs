//! Build script compiling the vendored MIT `RadioSim` C99 core and `sim_bridge.c`.

use std::env;
use std::path::PathBuf;
use std::process::Command;

fn main() {
    let manifest_dir = PathBuf::from(env::var("CARGO_MANIFEST_DIR").unwrap());
    let sim_core = manifest_dir.join("vendor/sim-core");
    let out_dir = PathBuf::from(env::var("OUT_DIR").unwrap());
    let cc = env::var("CC").unwrap_or_else(|_| "cc".to_string());

    let c_sources = [
        sim_core.join("h8sx.c"),
        sim_core.join("fram.c"),
        sim_core.join("dsp_mock.c"),
        sim_core.join("c674x.c"),
        sim_core.join("ft891_dsp_board.c"),
        sim_core.join("ft891_board.c"),
        manifest_dir.join("csrc/sim_bridge.c"),
    ];

    for hdr in [
        "h8sx.h",
        "fram.h",
        "dsp_mock.h",
        "c674x.h",
        "ft891_dsp_board.h",
        "ft891_board.h",
    ] {
        println!("cargo:rerun-if-changed={}", sim_core.join(hdr).display());
    }

    let mut objs = Vec::with_capacity(c_sources.len());
    for (idx, src) in c_sources.iter().enumerate() {
        println!("cargo:rerun-if-changed={}", src.display());
        let obj = out_dir.join(format!("obj_{idx}.o"));
        let status = Command::new(&cc)
            .args(["-std=c99", "-O2", "-c"])
            .arg(format!("-I{}", sim_core.display()))
            .arg(src)
            .arg("-o")
            .arg(&obj)
            .status()
            .expect("failed to invoke C compiler");
        assert!(status.success(), "cc failed on {}", src.display());
        objs.push(obj);
    }

    let lib_path = out_dir.join("libsim_bridge.a");
    let status = Command::new("ar")
        .arg("rcs")
        .arg(&lib_path)
        .args(&objs)
        .status()
        .expect("failed to invoke ar");
    assert!(status.success(), "ar failed");

    println!("cargo:rustc-link-search=native={}", out_dir.display());
    println!("cargo:rustc-link-lib=static=sim_bridge");
}
