//! A saved core state does not depend on the process history: two identical cores give
//! byte-identical snapshot files even when other cores were created and ran in between (the
//! code-generation counter is process-unique and not saved).
#![cfg(feature = "snapshot")]

mod common;

use common::*;
use sharc::NullBus;

fn saved() -> Vec<u8> {
    let mut s = machine(&[nop(), nop(), nop(), nop()]);
    let _ = s.run(&mut NullBus, 4, None);
    postcard::to_stdvec(&s.snapshot()).expect("serialize")
}

// TRLC-LINKS: REQ-SIM-020
#[test]
fn snapshot_bytes_do_not_depend_on_other_cores() {
    let a = saved();
    // other memories in this process take code generations meanwhile
    for _ in 0..3 {
        let _ = saved();
    }
    assert!(
        a == saved(),
        "snapshot bytes differ between identical cores"
    );
}
