use crate::sys::*;
use anyhow::{Context, Result, bail, ensure};
use launch_next::Component;
use serde_json::Value;
use std::{
    collections::BTreeMap,
    ffi::{CStr, CString},
    ptr::null_mut,
};

type StringMsg = rosidl_runtime_c__String;
type Request = composition_interfaces__srv__LoadNode_Request;
type Response = composition_interfaces__srv__LoadNode_Response;

fn assign(field: &mut StringMsg, s: &str) -> Result<()> {
    let s = CString::new(s)?;
    // SAFETY: field belongs to an initialized message. The C API copies the bytes.
    ensure!(
        unsafe { rosidl_runtime_c__String__assign(field, s.as_ptr()) },
        "assigning ROS string"
    );
    Ok(())
}

fn strings(seq: &mut rosidl_runtime_c__String__Sequence, values: &[String]) -> Result<()> {
    if values.is_empty() {
        return Ok(());
    }
    // SAFETY: fresh, empty sequence, allocated and freed by rosidl_runtime_c.
    unsafe {
        ensure!(
            rosidl_runtime_c__String__Sequence__init(seq, values.len()),
            "allocating string array"
        );
        for (i, s) in values.iter().enumerate() {
            assign(&mut *seq.data.add(i), s)?;
        }
    }
    Ok(())
}

fn value(dst: &mut rcl_interfaces__msg__ParameterValue, v: &Value) -> Result<()> {
    // Type tags follow rcl_interfaces/msg/ParameterType. Only fill the active field.
    macro_rules! array {
        ($items:expr, $field:ident, $init:ident, $get:ident) => {{
            let seq = &mut dst.$field;
            // SAFETY: each array starts empty and is initialized exactly once.
            // A failed conversion still leaves a valid sequence for the destructor.
            unsafe {
                ensure!($init(seq, $items.len()), "allocating parameter array");
                for (i, v) in $items.iter().enumerate() {
                    *seq.data.add(i) = v.$get().context("mixed array types")?;
                }
            }
        }};
    }
    dst.type_ = match v {
        Value::Bool(b) => {
            dst.bool_value = *b;
            1
        }
        Value::Number(n) if n.is_i64() => {
            dst.integer_value = n.as_i64().unwrap();
            2
        }
        Value::Number(n) if n.is_f64() => {
            dst.double_value = n.as_f64().unwrap();
            3
        }
        Value::String(s) => {
            assign(&mut dst.string_value, s)?;
            4
        }
        Value::Array(items) => match items.first().context("untyped empty array")? {
            Value::Bool(_) => {
                array!(
                    items,
                    bool_array_value,
                    rosidl_runtime_c__boolean__Sequence__init,
                    as_bool
                );
                6
            }
            Value::Number(n) if n.is_i64() => {
                array!(
                    items,
                    integer_array_value,
                    rosidl_runtime_c__int64__Sequence__init,
                    as_i64
                );
                7
            }
            Value::Number(n) if n.is_f64() => {
                array!(
                    items,
                    double_array_value,
                    rosidl_runtime_c__double__Sequence__init,
                    as_f64
                );
                8
            }
            Value::String(_) => {
                let values = items
                    .iter()
                    .map(|v| v.as_str().map(str::to_owned).context("mixed string array"))
                    .collect::<Result<Vec<_>>>()?;
                strings(&mut dst.string_array_value, &values)?;
                9
            }
            _ => bail!("unsupported parameter array"),
        },
        _ => bail!("unsupported parameter type"),
    };
    Ok(())
}

fn params(
    seq: &mut rcl_interfaces__msg__Parameter__Sequence,
    input: &BTreeMap<String, Value>,
) -> Result<()> {
    if input.is_empty() {
        return Ok(());
    }
    // SAFETY: this is a fresh sequence. The ROS initializer constructs all
    // input.len() elements, including their nested strings and sequences.
    unsafe {
        ensure!(
            rcl_interfaces__msg__Parameter__Sequence__init(seq, input.len()),
            "allocating parameters"
        );
        for (i, (key, v)) in input.iter().enumerate() {
            let entry = &mut *seq.data.add(i);
            assign(&mut entry.name, key)?;
            value(&mut entry.value, v).with_context(|| format!("setting {key}"))?;
        }
    }
    Ok(())
}

pub(super) struct Exchange {
    pub(super) request: *mut Request,
    pub(super) response: *mut Response,
}

impl Exchange {
    pub fn new(spec: &Component) -> Result<Self> {
        // SAFETY: the matching rosidl destructors handle every early-return path.
        let mut msg = Self {
            request: unsafe { composition_interfaces__srv__LoadNode_Request__create() },
            response: null_mut(),
        };
        let req = unsafe { msg.request.as_mut() }.context("creating LoadNode request")?;
        assign(&mut req.package_name, &spec.package)?;
        assign(&mut req.plugin_name, &spec.plugin)?;
        assign(&mut req.node_name, &spec.name)?;
        assign(&mut req.node_namespace, &spec.namespace)?;
        strings(&mut req.remap_rules, &spec.remaps)?;
        params(&mut req.parameters, &spec.parameters)?;
        params(&mut req.extra_arguments, &spec.extra_arguments)?;
        msg.response = unsafe { composition_interfaces__srv__LoadNode_Response__create() };
        ensure!(!msg.response.is_null(), "creating LoadNode response");
        Ok(msg)
    }

    pub fn result(&self) -> Result<(String, u64)> {
        // SAFETY: successful construction provides a live response. Its
        // strings are initialized by ROS and copied before the exchange drops.
        unsafe {
            let response = &*self.response;
            ensure!(
                response.success,
                "{}",
                CStr::from_ptr(response.error_message.data).to_string_lossy()
            );
            let name = CStr::from_ptr(response.full_node_name.data)
                .to_string_lossy()
                .into_owned();
            Ok((name, response.unique_id))
        }
    }
}

impl Drop for Exchange {
    fn drop(&mut self) {
        // SAFETY: each pointer is exclusively owned here, possibly null if construction failed.
        unsafe {
            if !self.request.is_null() {
                composition_interfaces__srv__LoadNode_Request__destroy(self.request);
            }
            if !self.response.is_null() {
                composition_interfaces__srv__LoadNode_Response__destroy(self.response);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    #[test]
    fn builds_ros_parameters_and_releases_owned_sequences() {
        let mut spec = Component {
            plugin: "test::Component".into(),
            remaps: vec!["foo:=bar".into()],
            ..Component::default()
        };
        for (i, v) in [
            json!(true),
            json!(-23),
            json!(0.5),
            json!("text"),
            json!([false, true]),
            json!([1, 2]),
            json!([-1.5, 0.25]),
            json!(["a", "b"]),
        ]
        .into_iter()
        .enumerate()
        {
            spec.parameters.insert(i.to_string(), v);
        }
        spec.extra_arguments
            .insert("use_intra_process_comms".into(), true.into());
        let exchange = Exchange::new(&spec).unwrap();
        // SAFETY: Exchange owns this initialized request for the whole test.
        unsafe {
            let req = &*exchange.request;
            assert_eq!(req.remap_rules.size, 1);
            assert_eq!(req.extra_arguments.size, 1);
            assert_eq!(req.parameters.size, 8);
            let params = std::slice::from_raw_parts(req.parameters.data, req.parameters.size);
            assert_eq!(
                params.iter().map(|p| p.value.type_).collect::<Vec<_>>(),
                [1, 2, 3, 4, 6, 7, 8, 9]
            );
            assert_eq!(params[1].value.integer_value, -23);
            assert_eq!(params[7].value.string_array_value.size, 2);
            assert_eq!(
                CStr::from_ptr((*params[7].value.string_array_value.data.add(1)).data),
                c"b"
            );
        }
        assert!(exchange.result().is_err());
    }

    #[test]
    fn failed_message_construction_is_fallible() {
        for invalid in [
            json!([]),
            json!(["a", false]),
            json!([1, 2.5]),
            json!("a\0b"),
            json!(null),
        ] {
            let mut spec = Component::default();
            spec.parameters.insert("invalid".into(), invalid);
            assert!(Exchange::new(&spec).is_err());
        }
    }
}
