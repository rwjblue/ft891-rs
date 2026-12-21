//! Live `RadioSim` integration test proving [`ft891_head::BridgeSession`] works inline
//! between real stock `MAIN 01-10` and a downstream control head (`HeadSession`),
//! transparently forwarding ACKs/screens while injecting synthetic VFO dial steps and
//! rewriting `0x20` toast overlays on the fly.

use ft891_head::{BridgeSession, HeadSession, MainFrame, Version};
use ft891_radiosim::VirtualBase;

fn step_bridge(
    base: &mut VirtualBase,
    bridge: &mut BridgeSession,
    panel: &mut HeadSession,
    total_ms: u32,
    mut on_panel_frame: impl FnMut(MainFrame<'_>),
) {
    let mut p_tx = [0u8; 32];
    let mut m_rx = [0u8; 512];
    let mut b_out = [0u8; 512];
    let mut ack_out = [0u8; 32];

    for _ in 0..total_ms {
        let powered = base.is_panel_powered();
        if powered {
            while let Some(bytes) = panel.next_tx(&mut p_tx) {
                for &b in bytes {
                    bridge.feed_from_panel(b);
                }
            }
            let n = bridge.drain_to_main(&mut b_out);
            if n > 0 {
                base.panel_write(&b_out[..n]);
            }
        }

        base.step_ms(1).unwrap();
        if !powered {
            continue;
        }

        let n = base.panel_read(&mut m_rx);
        for &b in &m_rx[..n] {
            bridge.feed_from_main(b);
        }
        let n = bridge.drain_to_panel(&mut b_out);
        for &b in &b_out[..n] {
            if let Some(frame) = panel.feed_byte(b) {
                on_panel_frame(frame);
            }
            if panel.has_urgent_tx()
                && let Some(ack) = panel.next_tx(&mut p_tx)
            {
                for &ab in ack {
                    bridge.feed_from_panel(ab);
                }
                let m = bridge.drain_to_main(&mut ack_out);
                if m > 0 {
                    base.panel_write(&ack_out[..m]);
                }
            }
        }
        panel.tick_ms(1);
        bridge.tick_ms(1);
        let n = bridge.drain_to_main(&mut b_out);
        if n > 0 {
            base.panel_write(&b_out[..n]);
        }
    }
}

#[test]
fn inline_bridge_relays_injects_dial_and_overlays_toast_against_real_main() {
    let Some(mut base) = VirtualBase::from_default_env().expect("load FT891_MAIN_BIN") else {
        eprintln!("skipping live bridge RadioSim test (set FT891_MAIN_BIN to enable)");
        return;
    };

    let mut bridge = BridgeSession::new();
    let mut stock_panel = HeadSession::new(Version::STOCK);

    // 1. Cold boot real stock MAIN 01-10 through the inline BridgeSession
    step_bridge(&mut base, &mut bridge, &mut stock_panel, 5_000, |_| {});
    assert!(
        stock_panel.is_ready(),
        "stock panel must complete 0xf0 handshake through bridge"
    );
    let start_freq = bridge
        .state()
        .main_freq_hz
        .expect("bridge should mirror real MAIN operating frequency");

    // 2. Inject synthetic VFO dial steps AND a live custom center toast from the bridge
    bridge.inject_main_dial(10);
    bridge.set_toast_override(Some((*b" JUNCTION BOX ", *b"   LIVE OK!   ")));

    let mut panel_saw_overlay = false;
    let mut panel_freq = start_freq;
    step_bridge(&mut base, &mut bridge, &mut stock_panel, 300, |f| {
        if let MainFrame::Operating(op) = f {
            if let Some(hz) = op.main_freq_hz() {
                panel_freq = hz;
            }
            if op.overlays().center_toast() && op.toast_center_line1() == b" JUNCTION BOX " {
                panel_saw_overlay = true;
            }
        }
    });

    assert!(
        panel_freq > start_freq,
        "bridge-injected VFO dial turns should tune real stock MAIN ({start_freq} -> {panel_freq})"
    );
    assert!(
        panel_saw_overlay,
        "downstream stock PANEL should receive checksum-valid rewritten 0x20 toast overlay"
    );
}
