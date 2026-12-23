//! Build script compiling the vendored MIT `RadioSim` C99 core and `sim_bridge.c`.

use std::env;
use std::path::PathBuf;

fn main() {
    let manifest_dir = PathBuf::from(env::var("CARGO_MANIFEST_DIR").unwrap());
    let sim_core = manifest_dir.join("vendor/sim-core");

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
    for src in &c_sources {
        println!("cargo:rerun-if-changed={}", src.display());
    }

    cc::Build::new()
        .flag_if_supported("-std=c99")
        .opt_level(2)
        .include(&sim_core)
        .files(&c_sources)
        .warnings(false)
        .compile("sim_bridge");
}
