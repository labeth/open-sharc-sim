// ENGMODEL-OWNER-UNIT: FU-SHARC
//! Programs built by the open toolchain, for the tests.

/// Assemble (with line info) and link `src` for the ADSP-21469; returns the ELF bytes.
pub fn build(src: &str) -> Vec<u8> {
    let opts = sharc_as::Options {
        debug: true,
        ..Default::default()
    };
    let (obj, d) = sharc_as::assemble_str("prog.s", src, &opts);
    let obj = obj.unwrap_or_else(|| panic!("assembly failed: {:?}", d.errors));
    let memtext = std::fs::read_to_string(concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../../open-sharc-toolchain/crates/sharc-ld/mem/adsp21469.mem"
    ))
    .unwrap();
    let mem = sharc_ld::memory::MemoryMap::parse(&memtext).unwrap();
    let out = sharc_ld::link(
        &[sharc_ld::Input {
            name: "prog.s".into(),
            obj,
        }],
        &mem,
        &sharc_ld::Options::default(),
    )
    .unwrap_or_else(|e| panic!("link: {}", e.0));
    out.exe.to_bytes()
}
