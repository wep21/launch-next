//! One-shot ROS 2 service client. No subprocesses or Python ROS CLI.
#[allow(
    non_camel_case_types,
    non_upper_case_globals,
    non_snake_case,
    unused,
    clippy::all
)]
mod sys {
    include!(concat!(env!("OUT_DIR"), "/bindings.rs"));
}

mod message;

use anyhow::{Context, Result, bail, ensure};
use launch_next::Load;
use std::{
    ffi::{CStr, CString},
    io, ptr, thread,
    time::{Duration, Instant},
};
use sys::*;

fn check(code: rcl_ret_t) -> Result<()> {
    if code == 0 {
        return Ok(());
    }
    // SAFETY: rcutils returns a fixed-size NUL-terminated error buffer by value.
    unsafe {
        let msg = rcutils_get_error_string();
        let text = CStr::from_ptr(msg.str_.as_ptr())
            .to_string_lossy()
            .into_owned();
        rcutils_reset_error();
        bail!("rcl error {code}: {text}")
    }
}

// A boxed session keeps addresses stable for rcl's internal references.
// The stage records exactly which handles need finalization on early return.
struct Client {
    context: rcl_context_t,
    node: rcl_node_t,
    client: rcl_client_t,
    stage: u8,
}

impl Drop for Client {
    fn drop(&mut self) {
        // SAFETY: initialized handles are released once in reverse dependency order.
        unsafe {
            if self.stage >= 3 {
                rcl_client_fini(&mut self.client, &mut self.node);
            }
            if self.stage >= 2 {
                rcl_node_fini(&mut self.node);
            }
            if self.stage >= 1 {
                rcl_shutdown(&mut self.context);
                rcl_context_fini(&mut self.context);
            }
        }
    }
}

impl Client {
    fn open(service: &str) -> Result<Box<Self>> {
        let name = CString::new(format!("launch_next_{}", std::process::id()))?;
        let service = CString::new(service)?;
        // SAFETY: zero constructors and matching init/fini routines come from
        // the same installed ROS ABI. Strings live through the init calls.
        unsafe {
            let mut session = Box::new(Self {
                context: rcl_get_zero_initialized_context(),
                node: rcl_get_zero_initialized_node(),
                client: rcl_get_zero_initialized_client(),
                stage: 0,
            });
            let mut options = rcl_get_zero_initialized_init_options();
            check(rcl_init_options_init(
                &mut options,
                rcutils_get_default_allocator(),
            ))?;
            let init = check(rcl_init(0, ptr::null(), &options, &mut session.context));
            rcl_init_options_fini(&mut options);
            init?;
            session.stage = 1;
            let mut node_options = rcl_node_get_default_options();
            node_options.enable_rosout = false;
            let init = check(rcl_node_init(
                &mut session.node,
                name.as_ptr(),
                c"/".as_ptr(),
                &mut session.context,
                &node_options,
            ));
            rcl_node_options_fini(&mut node_options);
            init?;
            session.stage = 2;
            let ts = rosidl_typesupport_c__get_service_type_support_handle__composition_interfaces__srv__LoadNode();
            ensure!(!ts.is_null(), "missing LoadNode typesupport");
            check(rcl_client_init(
                &mut session.client,
                &session.node,
                ts,
                service.as_ptr(),
                &rcl_client_get_default_options(),
            ))?;
            session.stage = 3;
            Ok(session)
        }
    }

    fn load(&self, batch: Load) -> Result<()> {
        let timeout = Duration::try_from_secs_f64(batch.timeout_sec)?;
        let start = Instant::now();
        loop {
            let mut ready = false;
            // SAFETY: both handles are initialized and live throughout this call.
            check(unsafe {
                rcl_service_server_is_available(&self.node, &self.client, &mut ready)
            })?;
            if ready {
                break;
            }
            ensure!(
                start.elapsed() < timeout,
                "service discovery timed out for {}",
                batch.target
            );
            thread::sleep(Duration::from_millis(50));
        }
        for component in batch.components {
            let exchange = message::Exchange::new(&component)?;
            let mut sequence = 0;
            // SAFETY: request and response are initialized LoadNode messages
            // matching the type support used to create this client.
            check(unsafe {
                rcl_send_request(&self.client, exchange.request.cast(), &mut sequence)
            })?;
            let start = Instant::now();
            let mut header = rmw_request_id_t {
                writer_guid: [0; 16],
                sequence_number: 0,
            };
            loop {
                let ret = unsafe {
                    rcl_take_response(&self.client, &mut header, exchange.response.cast())
                };
                if ret != RCL_RET_CLIENT_TAKE_FAILED as rcl_ret_t {
                    check(ret)?;
                    if header.sequence_number == sequence {
                        break;
                    }
                }
                ensure!(
                    start.elapsed() < timeout,
                    "response timed out for {}",
                    component.plugin
                );
                thread::sleep(Duration::from_millis(15));
            }
            let (name, id) = exchange
                .result()
                .with_context(|| format!("loading {}", component.plugin))?;
            eprintln!("[launch-next] loaded {name} in {} (id {id})", batch.target);
        }
        Ok(())
    }
}

fn main() -> Result<()> {
    let load: Load = serde_json::from_reader(io::stdin().lock())
        .context("expected a component request on stdin")?;
    let service = format!("{}/_container/load_node", load.target.trim_end_matches('/'));
    Client::open(&service)?.load(load)
}
