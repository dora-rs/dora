//! End-to-end loopback assertion node for `examples/rtos-bridge/dataflow-loopback.yml`.
//!
//! Sends 5 `cmd_vel` Arrow `StructArray` (`{ vx: f32, wz: f32 }`) frames,
//! verifies all 5 `odom_echo` replies match within `1e-5`, verifies at least
//! one `rtos_status` frame reports `peer_online == true` and `link_state == 1`
//! (`ONLINE`), and exits cleanly with status 0.

use arrow::array::{Array, ArrayRef, BooleanArray, Float32Array, StructArray, UInt32Array};
use arrow::datatypes::{DataType, Field, Fields};
use dora_node_api::{DoraNode, Event, MetadataParameters, dora_core::config::DataId};
use eyre::{Result, bail, eyre};
use std::sync::Arc;
use std::time::{Duration, Instant};

const TEST_COMMANDS: [(f32, f32); 5] = [
    (0.5, -0.25),
    (1.0, 0.5),
    (-0.75, 1.25),
    (1.5, -1.0),
    (0.25, 0.125),
];
const ECHO_TOLERANCE: f32 = 1e-5;
const LINK_STATE_ONLINE: u32 = 1;
const E2E_DEADLINE: Duration = Duration::from_secs(15);
const RECV_POLL: Duration = Duration::from_millis(50);

fn make_cmd_vel_arrow(vx: f32, wz: f32) -> Result<ArrayRef> {
    let fields = Fields::from(vec![
        Field::new("vx", DataType::Float32, false),
        Field::new("wz", DataType::Float32, false),
    ]);
    let st = StructArray::try_new(
        fields,
        vec![
            Arc::new(Float32Array::from(vec![vx])),
            Arc::new(Float32Array::from(vec![wz])),
        ],
        None,
    )
    .map_err(|e| eyre!("building cmd_vel StructArray: {e}"))?;
    Ok(Arc::new(st))
}

fn extract_odom_echo(arr: &dyn Array) -> Result<(f32, f32)> {
    let st = arr
        .as_any()
        .downcast_ref::<StructArray>()
        .ok_or_else(|| eyre!("odom_echo expected StructArray, got {:?}", arr.data_type()))?;
    let vx = st
        .column_by_name("vx")
        .ok_or_else(|| eyre!("odom_echo missing 'vx' field"))?
        .as_any()
        .downcast_ref::<Float32Array>()
        .ok_or_else(|| eyre!("odom_echo 'vx' is not Float32Array"))?
        .value(0);
    let wz = st
        .column_by_name("wz")
        .ok_or_else(|| eyre!("odom_echo missing 'wz' field"))?
        .as_any()
        .downcast_ref::<Float32Array>()
        .ok_or_else(|| eyre!("odom_echo 'wz' is not Float32Array"))?
        .value(0);
    Ok((vx, wz))
}

fn extract_status_online(arr: &dyn Array) -> Result<(bool, u32)> {
    let st = arr.as_any().downcast_ref::<StructArray>().ok_or_else(|| {
        eyre!(
            "rtos_status expected StructArray, got {:?}",
            arr.data_type()
        )
    })?;
    let peer_online = st
        .column_by_name("peer_online")
        .ok_or_else(|| eyre!("rtos_status missing 'peer_online' field"))?
        .as_any()
        .downcast_ref::<BooleanArray>()
        .ok_or_else(|| eyre!("rtos_status 'peer_online' is not BooleanArray"))?
        .value(0);
    let link_state = st
        .column_by_name("link_state")
        .ok_or_else(|| eyre!("rtos_status missing 'link_state' field"))?
        .as_any()
        .downcast_ref::<UInt32Array>()
        .ok_or_else(|| eyre!("rtos_status 'link_state' is not UInt32Array"))?
        .value(0);
    Ok((peer_online, link_state))
}

fn main() -> Result<()> {
    let (mut node, mut events) =
        DoraNode::init_from_env().map_err(|e| eyre!("DoraNode init: {e}"))?;

    let cmd_out = DataId::from("cmd_vel".to_owned());
    let started = Instant::now();
    let mut sent_count = 0usize;
    let mut verified_echos = 0usize;
    let mut saw_online_status = false;

    loop {
        if started.elapsed() > E2E_DEADLINE {
            bail!(
                "loopback-tester timed out after {:?} (sent={sent_count}/{}, verified_echos={verified_echos}/{}, saw_online_status={saw_online_status})",
                E2E_DEADLINE,
                TEST_COMMANDS.len(),
                TEST_COMMANDS.len()
            );
        }

        let Some(event) = events.recv_timeout(RECV_POLL) else {
            continue;
        };

        match event {
            Event::Input { id, data, .. } => match id.as_str() {
                "tick" => {
                    if sent_count < TEST_COMMANDS.len() {
                        let (vx, wz) = TEST_COMMANDS[sent_count];
                        let arr = make_cmd_vel_arrow(vx, wz)?;
                        node.send_output(cmd_out.clone(), MetadataParameters::default(), arr)
                            .map_err(|e| eyre!("send_output cmd_vel: {e}"))?;
                        sent_count += 1;
                    } else if !saw_online_status {
                        // Keep the 100 ms RTOS watchdog alive while waiting for 10 Hz `rtos_status`.
                        let (vx, wz) = TEST_COMMANDS[TEST_COMMANDS.len() - 1];
                        let arr = make_cmd_vel_arrow(vx, wz)?;
                        node.send_output(cmd_out.clone(), MetadataParameters::default(), arr)
                            .map_err(|e| eyre!("send_output keepalive cmd_vel: {e}"))?;
                    }
                }
                "odom_echo" => {
                    let arr: ArrayRef = data.into();
                    let (vx, wz) = extract_odom_echo(arr.as_ref())?;
                    if verified_echos < TEST_COMMANDS.len() {
                        let (exp_vx, exp_wz) = TEST_COMMANDS[verified_echos];
                        if (vx - exp_vx).abs() > ECHO_TOLERANCE
                            || (wz - exp_wz).abs() > ECHO_TOLERANCE
                        {
                            bail!(
                                "odom_echo #{verified_echos} mismatch: expected ({exp_vx}, {exp_wz}), got ({vx}, {wz})"
                            );
                        }
                        verified_echos += 1;
                    }
                }
                "rtos_status" => {
                    let arr: ArrayRef = data.into();
                    let (peer_online, link_state) = extract_status_online(arr.as_ref())?;
                    if peer_online && link_state == LINK_STATE_ONLINE {
                        saw_online_status = true;
                    }
                }
                _ => {}
            },
            Event::Stop(_) => break,
            _ => {}
        }

        if verified_echos >= TEST_COMMANDS.len() && saw_online_status {
            println!(
                "loopback-tester: verified {verified_echos}/{} odom_echo frames and ONLINE rtos_status",
                TEST_COMMANDS.len()
            );
            break;
        }
    }

    if verified_echos < TEST_COMMANDS.len() || !saw_online_status {
        bail!(
            "loopback-tester finished incomplete: verified_echos={verified_echos}/{}, saw_online_status={saw_online_status}",
            TEST_COMMANDS.len()
        );
    }

    Ok(())
}
