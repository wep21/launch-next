use std::{env, fs, path::PathBuf};

fn main() {
    println!("cargo:rerun-if-env-changed=AMENT_PREFIX_PATH");
    let ament = env::var_os("AMENT_PREFIX_PATH")
        .expect("source a ROS 2 environment before building launch-next-ros");
    let mut builder = bindgen::Builder::default()
        .header_contents("ros.h", r#"
#include <rcl/rcl.h>
#include <rcl/graph.h>
#include <rcl/error_handling.h>
#include <composition_interfaces/srv/load_node.h>
#include <rcl_interfaces/msg/parameter.h>
#include <rosidl_runtime_c/string_functions.h>
#include <rosidl_runtime_c/primitives_sequence_functions.h>
"#)
        .parse_callbacks(Box::new(bindgen::CargoCallbacks::new()))
        .layout_tests(false)
        .generate_comments(false)
        .allowlist_var("RCL_RET_CLIENT_TAKE_FAILED")
        .allowlist_function("rcl_(init|shutdown|init_options_.*|context_fini|node_.*|client_.*|service_server_is_available|get_zero_initialized_.*|send_request|take_response)")
        .allowlist_function("rcutils_(get_default_allocator|get_error_string|reset_error)")
        .allowlist_function("rosidl_typesupport_c__get_service_type_support_handle__composition_interfaces__srv__LoadNode")
        .allowlist_function("composition_interfaces__srv__LoadNode_(Request|Response)__(create|destroy)")
        .allowlist_function("rcl_interfaces__msg__Parameter__Sequence__init")
        .allowlist_function("rosidl_runtime_c__String__assign")
        .allowlist_function("rosidl_runtime_c__(String|boolean|int64|double)__Sequence__init");

    for prefix in env::split_paths(&ament) {
        let include = prefix.join("include");
        if let Ok(dirs) = fs::read_dir(&include) {
            builder = builder.clang_arg(format!("-I{}", include.display()));
            for item in dirs.flatten() {
                let dir = item.path();
                // ROS 2 installs headers as include/<package>/<package>/*.h.
                if dir.join(item.file_name()).is_dir() {
                    builder = builder.clang_arg(format!("-I{}", dir.display()));
                }
            }
        }
        println!(
            "cargo:rustc-link-search=native={}",
            prefix.join("lib").display()
        );
    }
    for lib in [
        "rcl",
        "rcutils",
        "composition_interfaces__rosidl_typesupport_c",
        "composition_interfaces__rosidl_generator_c",
        "rcl_interfaces__rosidl_generator_c",
        "rosidl_runtime_c",
    ] {
        println!("cargo:rustc-link-lib={lib}");
    }
    let out = PathBuf::from(env::var_os("OUT_DIR").unwrap());
    builder
        .generate()
        .expect("generating ROS 2 C bindings")
        .write_to_file(out.join("bindings.rs"))
        .unwrap();
}
