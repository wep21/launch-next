//! Compile a deliberately closed, declarative subset of .launch.py. This is
//! syntax translation only. Never load modules or execute Python code.
use crate::frontend::Entity;
use anyhow::{Context, Result, bail, ensure};
use ruff_python_ast::{Expr, ExprCall, Operator, Stmt};
use ruff_python_parser::parse_module;
use ruff_text_size::Ranged;
use std::collections::BTreeMap;

#[derive(Clone)]
enum Value {
    Literal(String),
    Text(String),
    List(Vec<Value>),
    Dict(Vec<(String, Value)>),
    Condition(String, String),
    Action(Entity),
    Rewrite(Entity),
    ParameterFile(Entity),
    Description(Vec<Entity>),
}

impl Value {
    fn text(self) -> Result<String> {
        match self {
            Self::Literal(s) | Self::Text(s) => Ok(s),
            _ => bail!("expected a scalar or substitution"),
        }
    }
    fn list(self) -> Result<Vec<Value>> {
        match self {
            Self::List(v) => Ok(v),
            _ => bail!("expected a list or tuple"),
        }
    }
    fn action(self) -> Result<Entity> {
        match self {
            Self::Action(e) => Ok(e),
            _ => bail!("expected a launch action"),
        }
    }
    fn actions(self) -> Result<Vec<Entity>> {
        self.list()?.into_iter().map(Value::action).collect()
    }

    // Preserve literal strings (including "true" and "123") when translating
    // a typed Python parameter to the frontend's YAML value representation.
    fn parameter(self) -> Result<String> {
        match self {
            Self::Literal(s) => Ok(serde_json::to_string(&s)?),
            Self::Text(s) => Ok(s),
            Self::List(items) => {
                let values = items
                    .into_iter()
                    .map(Self::parameter)
                    .collect::<Result<Vec<_>>>()?;
                Ok(format!("[{}]", values.join(", ")))
            }
            _ => bail!("expected a parameter scalar or array"),
        }
    }

    // Bound copying when a name is repeatedly referenced in nested lists.
    fn cost(&self) -> usize {
        fn entity(e: &Entity) -> usize {
            1 + e.attrs.values().map(String::len).sum::<usize>()
                + e.children.iter().map(entity).sum::<usize>()
        }
        1 + match self {
            Self::Literal(s) | Self::Text(s) | Self::Condition(_, s) => s.len(),
            Self::List(items) => items.iter().map(Value::cost).sum(),
            Self::Dict(items) => items.iter().map(|(k, v)| k.len() + v.cost()).sum(),
            Self::Action(e) | Self::Rewrite(e) | Self::ParameterFile(e) => entity(e),
            Self::Description(items) => items.iter().map(entity).sum(),
        }
    }
}

struct Compiler<'a> {
    source: &'a str,
    imports: BTreeMap<String, String>,
    locals: BTreeMap<String, Value>,
    remaining: usize,
}

pub(crate) fn compile(source: &str) -> Result<Vec<Entity>> {
    let parsed = parse_module(source).map_err(|e| anyhow::anyhow!("{e}"))?;
    let mut compiler = Compiler {
        source,
        imports: BTreeMap::new(),
        locals: BTreeMap::new(),
        remaining: 1_000_000,
    };
    let mut generator = None;
    for stmt in parsed.suite() {
        match stmt {
            Stmt::Expr(expr) if expr.value.is_string_literal_expr() => {}
            Stmt::ImportFrom(i) if i.level == 0 => {
                let module = i.module.as_ref().context("missing import module")?;
                for alias in &i.names {
                    ensure!(alias.name.as_str() != "*", "star imports are unsupported");
                    compiler.import(
                        alias.asname.as_ref().unwrap_or(&alias.name).as_str(),
                        format!("{module}.{}", alias.name),
                    )?;
                }
            }
            Stmt::Import(i) => {
                for alias in &i.names {
                    let name = alias.name.as_str();
                    let root = name.split('.').next().unwrap();
                    if let Some(asname) = &alias.asname {
                        compiler.import(asname.as_str(), name.into())?;
                    } else {
                        compiler.import(root, root.into())?;
                    }
                }
            }
            Stmt::FunctionDef(f) if f.name.as_str() == "generate_launch_description" => {
                ensure!(
                    !f.is_async
                        && f.parameters.is_empty()
                        && f.decorator_list.is_empty()
                        && f.returns.as_ref().is_none_or(|ret| compiler
                            .symbol(ret, 0)
                            .is_ok_and(|s| s == "launch.LaunchDescription"))
                        && generator.replace(f).is_none(),
                    "expected one undecorated generate_launch_description()"
                );
            }
            _ => bail!("line {}: unsupported module statement", compiler.line(stmt)),
        }
    }
    let body = &generator
        .context("missing generate_launch_description()")?
        .body;
    for (i, stmt) in body.iter().enumerate() {
        let result = compiler
            .statement(stmt)
            .with_context(|| format!("Python line {}", compiler.line(stmt)))?;
        if let Some(actions) = result {
            ensure!(i + 1 == body.len(), "return must end the function");
            return Ok(actions);
        }
    }
    bail!("missing return of LaunchDescription")
}

impl Compiler<'_> {
    fn line(&self, node: &impl Ranged) -> usize {
        self.source[..usize::from(node.start())]
            .bytes()
            .filter(|&b| b == b'\n')
            .count()
            + 1
    }

    fn import(&mut self, key: &str, path: String) -> Result<()> {
        ensure!(
            matches!(
                path.split('.').next(),
                Some("launch" | "launch_ros" | "os" | "ament_index_python" | "nav2_common")
            ),
            "unsupported import '{path}'"
        );
        ensure!(
            self.imports.get(key).is_none_or(|old| *old == path),
            "redefined import {key}"
        );
        self.imports.insert(key.into(), path);
        Ok(())
    }

    fn statement(&mut self, stmt: &Stmt) -> Result<Option<Vec<Entity>>> {
        match stmt {
            Stmt::Expr(expr) if expr.value.is_string_literal_expr() => {}
            Stmt::Assign(assign) => {
                let [Expr::Name(target)] = assign.targets.as_slice() else {
                    bail!("expected a single name assignment")
                };
                let key = target.id.as_str();
                ensure!(
                    !self.imports.contains_key(key)
                        && !self.locals.contains_key(key)
                        && key != "__file__",
                    "rebinding {key} is unsupported"
                );
                let value = self.eval(&assign.value, 0)?;
                self.locals.insert(key.into(), value);
            }
            Stmt::Expr(expr) => {
                let call = expr.value.as_call_expr().context("expected add_action")?;
                let method = call
                    .func
                    .as_attribute_expr()
                    .context("expected add_action")?;
                ensure!(
                    matches!(method.attr.as_str(), "add_action" | "add_entity")
                        && call.arguments.keywords.is_empty(),
                    "unsupported method '{}'",
                    method.attr
                );
                let name = method
                    .value
                    .as_name_expr()
                    .context("expected a LaunchDescription variable")?;
                let [action] = call.arguments.args.as_ref() else {
                    bail!("expected one action")
                };
                let action = self.eval(action, 0)?.action()?;
                let Some(Value::Description(list)) = self.locals.get_mut(name.id.as_str()) else {
                    bail!("expected a LaunchDescription variable")
                };
                list.push(action);
            }
            Stmt::Return(ret) => {
                let value = ret.value.as_deref().context("missing return value")?;
                if let Expr::Name(name) = value
                    && let Some(Value::Description(actions)) = self.locals.remove(name.id.as_str())
                {
                    return Ok(Some(actions));
                }
                let Value::Description(actions) = self.eval(value, 0)? else {
                    bail!("expected LaunchDescription")
                };
                return Ok(Some(actions));
            }
            _ => bail!("unsupported Python statement"),
        }
        Ok(None)
    }

    fn symbol(&self, expr: &Expr, depth: usize) -> Result<String> {
        ensure!(depth < 64, "excessive attribute nesting");
        match expr {
            Expr::Name(n) => self
                .imports
                .get(n.id.as_str())
                .cloned()
                .with_context(|| format!("unknown call '{}'", n.id)),
            Expr::Attribute(a) => Ok(format!("{}.{}", self.symbol(&a.value, depth + 1)?, a.attr)),
            _ => bail!("unsupported callable"),
        }
    }

    fn eval(&mut self, expr: &Expr, depth: usize) -> Result<Value> {
        ensure!(depth < 64, "excessive Python nesting");
        let mut sequence = |items: &[Expr]| -> Result<Value> {
            Ok(Value::List(
                items
                    .iter()
                    .map(|x| self.eval(x, depth + 1))
                    .collect::<Result<_>>()?,
            ))
        };
        Ok(match expr {
            Expr::StringLiteral(s) => {
                let text = s.value.to_str();
                ensure!(
                    !text.contains("$("),
                    "XML substitutions in Python literals are unsupported"
                );
                Value::Literal(text.to_owned())
            }
            Expr::NumberLiteral(n) => Value::Text(self.source[n.range()].to_owned()),
            Expr::BooleanLiteral(b) => Value::Text(b.value.to_string()),
            Expr::Name(n) if n.id.as_str() == "__file__" => Value::Text("$(filename)".into()),
            Expr::Name(n) => {
                let value = self
                    .locals
                    .get(n.id.as_str())
                    .with_context(|| format!("unknown binding '{}'", n.id))?;
                ensure!(
                    !matches!(value, Value::Description(_)),
                    "aliasing a LaunchDescription is unsupported"
                );
                self.remaining = self
                    .remaining
                    .checked_sub(value.cost())
                    .context("Python expansion budget exceeded")?;
                value.clone()
            }
            Expr::BinOp(b) if b.op == Operator::Add => {
                let mut left = self.eval(&b.left, depth + 1)?.list()?;
                left.extend(self.eval(&b.right, depth + 1)?.list()?);
                Value::List(left)
            }
            Expr::List(l) => sequence(&l.elts)?,
            Expr::Tuple(t) => sequence(&t.elts)?,
            Expr::Dict(d) => {
                let mut pairs = Vec::new();
                for item in &d.items {
                    let key = self
                        .eval(
                            item.key.as_ref().context("dict spread is unsupported")?,
                            depth + 1,
                        )?
                        .text()?;
                    ensure!(
                        !pairs.iter().any(|(k, _)| k == &key),
                        "duplicate key '{key}'"
                    );
                    pairs.push((key, self.eval(&item.value, depth + 1)?));
                }
                Value::Dict(pairs)
            }
            Expr::Call(c) => self.call(c, depth + 1)?,
            _ => bail!("unsupported Python expression on line {}", self.line(expr)),
        })
    }

    fn call(&mut self, call: &ExprCall, depth: usize) -> Result<Value> {
        if let Expr::Attribute(attr) = call.func.as_ref()
            && attr.attr.as_str() == "items"
            && call.arguments.is_empty()
        {
            let items = self.eval(&attr.value, depth)?;
            ensure!(matches!(items, Value::Dict(_)), "expected a dictionary");
            return Ok(items);
        }
        let name = self.symbol(&call.func, 0)?;
        let positions: &[&str] = match name.as_str() {
            "launch.LaunchDescription" => &["initial_entities"],
            "launch.actions.DeclareLaunchArgument"
            | "launch.actions.DeclareBooleanLaunchArgument" => &["name"],
            "launch.actions.IncludeLaunchDescription" => &["launch_description_source"],
            "launch.actions.GroupAction" => &["actions"],
            "launch.actions.SetLaunchConfiguration" | "launch.actions.SetEnvironmentVariable" => {
                &["name", "value"]
            }
            "launch_ros.actions.PushROSNamespace" | "launch_ros.actions.PushRosNamespace" => {
                &["namespace"]
            }
            "launch.substitutions.LaunchConfiguration" => &["variable_name"],
            "nav2_common.launch.LaunchConfigAsBool" => &["name"],
            "launch.substitutions.PythonExpression" => &["expression"],
            "launch.substitutions.EqualsSubstitution"
            | "launch.substitutions.NotEqualsSubstitution" => &["left", "right"],
            "launch_ros.actions.SetParameter" => &["name", "value"],
            "launch_ros.descriptions.ParameterFile" => &["param_file"],
            "launch.substitutions.PathJoinSubstitution" => &["substitutions"],
            "launch_ros.substitutions.FindPackageShare"
            | "ament_index_python.packages.get_package_share_directory" => &["package"],
            "launch.conditions.IfCondition" | "launch.conditions.UnlessCondition" => {
                &["predicate_expression"]
            }
            "launch.launch_description_sources.PythonLaunchDescriptionSource"
            | "launch.launch_description_sources.AnyLaunchDescriptionSource" => {
                &["launch_file_path"]
            }
            "os.path.dirname" => &["path"],
            "os.path.join" => {
                ensure!(
                    call.arguments.keywords.is_empty() && !call.arguments.args.is_empty(),
                    "expected path parts"
                );
                let parts = call
                    .arguments
                    .args
                    .iter()
                    .map(|e| self.eval(e, depth))
                    .collect::<Result<_>>()?;
                return join_path(parts);
            }
            _ => &[],
        };
        let mut args = Fields::new();
        ensure!(
            call.arguments.args.len() <= positions.len(),
            "unsupported positional arguments to {name}"
        );
        for (key, expr) in positions.iter().zip(&call.arguments.args) {
            args.insert((*key).into(), self.eval(expr, depth)?);
        }
        for kw in &call.arguments.keywords {
            let key = kw
                .arg
                .as_ref()
                .context("keyword spread is unsupported")?
                .to_string();
            ensure!(!args.contains_key(&key), "duplicate argument '{key}'");
            args.insert(key, self.eval(&kw.value, depth)?);
        }
        let value = construct(&name, &mut args, self.line(call))?;
        ensure!(
            args.is_empty(),
            "unsupported fields on {name}: {:?}",
            args.keys().collect::<Vec<_>>()
        );
        Ok(value)
    }
}

type Fields = BTreeMap<String, Value>;

fn take(args: &mut Fields, key: &str) -> Result<Value> {
    args.remove(key).with_context(|| format!("missing '{key}'"))
}

fn words(values: Vec<Value>) -> Result<String> {
    let mut parts = Vec::new();
    for value in values {
        let s = value.text()?;
        if s.contains("$(") {
            // Substitutions are parsed recursively, with an independent quote state.
            ensure!(
                s.starts_with("$(") && s.ends_with(')'),
                "invalid substitution"
            );
            parts.push(s);
        } else {
            parts.push(format!(
                "'{}'",
                s.replace('\\', "\\\\").replace('\'', "\\'")
            ));
        }
    }
    Ok(parts.join(" "))
}

fn join_path(parts: Vec<Value>) -> Result<Value> {
    ensure!(!parts.is_empty(), "empty path");
    Ok(Value::Text(format!("$(path-join {})", words(parts)?)))
}

fn child<const N: usize>(tag: &str, fields: [(&str, String); N]) -> Entity {
    Entity {
        tag: tag.into(),
        attrs: fields.into_iter().map(|(k, v)| (k.into(), v)).collect(),
        ..Entity::default()
    }
}

// Recognize structural boolean patterns before any arguments are substituted.
// Never evaluate a string as a Python expression.
fn boolean_expression(parts: Vec<Value>) -> Result<Value> {
    let mut parts = parts.as_slice();
    let negated = matches!(parts.first(),Some(Value::Literal(op)) if op.trim()=="not");
    if negated {
        parts = &parts[1..];
    }
    let operand = |v: &Value| match v {
        Value::Text(s) if s.starts_with("$(config-as-bool ") => Ok(s.clone()),
        _ => bail!("expected a boolean launch configuration"),
    };
    let (first, tail) = parts.split_first().context("empty PythonExpression")?;
    let mut out = operand(first)?;
    if negated {
        out = format!("$(not {out})");
    }
    match tail {
        [] => {}
        [Value::Literal(op), right] if matches!(op.trim(), "and" | "or") => {
            out = format!("$({} {out} {})", op.trim(), operand(right)?);
        }
        _ => bail!("unsupported PythonExpression"),
    }
    Ok(Value::Text(out))
}

fn construct(name: &str, args: &mut Fields, line: usize) -> Result<Value> {
    let (tag, fields): (&str, &[(&str, &str)]) = match name {
        "nav2_common.launch.LaunchConfigAsBool" => {
            let key = words(vec![take(args, "name")?])?;
            return Ok(Value::Text(format!("$(config-as-bool $(var {key}))")));
        }
        "launch.substitutions.EqualsSubstitution"
        | "launch.substitutions.NotEqualsSubstitution" => {
            let op = if name.ends_with(".EqualsSubstitution") {
                "equals"
            } else {
                "not-equals"
            };
            let pair = words(vec![take(args, "left")?, take(args, "right")?])?;
            return Ok(Value::Text(format!("$({op} {pair})")));
        }
        "launch.substitutions.PythonExpression" => {
            return boolean_expression(take(args, "expression")?.list()?);
        }
        "nav2_common.launch.RewrittenYaml" => {
            let mut e = child("param", [("from", take(args, "source_file")?.text()?)]);
            for key in ["root_key", "convert_types"] {
                if let Some(value) = args.remove(key) {
                    e.attrs.insert(key.into(), value.text()?);
                }
            }
            for (field, tag) in [
                ("param_rewrites", "rewrite_param"),
                ("value_rewrites", "rewrite_value"),
            ] {
                if let Some(values) = args.remove(field) {
                    let Value::Dict(entries) = values else {
                        bail!("expected a rewrite mapping")
                    };
                    for (key, value) in entries {
                        ensure!(
                            tag != "rewrite_param" || !key.contains('.'),
                            "dotted parameter rewrites are unsupported"
                        );
                        e.children
                            .push(child(tag, [("name", key), ("value", value.text()?)]));
                    }
                }
            }
            return Ok(Value::Rewrite(e));
        }
        "launch_ros.descriptions.ParameterFile" => {
            let mut e = match take(args, "param_file")? {
                Value::Rewrite(e) => e,
                other => child("param", [("from", other.text()?)]),
            };
            if let Some(allow) = args.remove("allow_substs") {
                e.attrs.insert("allow_substs".into(), allow.text()?);
            }
            return Ok(Value::ParameterFile(e));
        }
        "launch_ros.actions.SetParameter" => {
            ("set_parameter", &[("name", "name"), ("value", "value")])
        }
        "launch.LaunchDescription" => {
            let list = args
                .remove("initial_entities")
                .map(Value::actions)
                .transpose()?
                .unwrap_or_default();
            return Ok(Value::Description(list));
        }
        "launch.launch_description_sources.PythonLaunchDescriptionSource"
        | "launch.launch_description_sources.AnyLaunchDescriptionSource" => {
            return Ok(Value::Text(take(args, "launch_file_path")?.text()?));
        }
        "launch.substitutions.ThisLaunchFileDir" => return Ok(Value::Text("$(dirname)".into())),
        "launch.substitutions.ThisLaunchFile" => return Ok(Value::Text("$(filename)".into())),
        "os.path.dirname" => {
            ensure!(
                take(args, "path")?.text()? == "$(filename)",
                "only dirname(__file__) is supported"
            );
            return Ok(Value::Text("$(dirname)".into()));
        }
        "launch.substitutions.PathJoinSubstitution" => {
            return join_path(take(args, "substitutions")?.list()?);
        }
        "launch.substitutions.LaunchConfiguration"
        | "launch_ros.substitutions.FindPackageShare"
        | "ament_index_python.packages.get_package_share_directory" => {
            let (sub, key) = if name.ends_with(".LaunchConfiguration") {
                ("var", "variable_name")
            } else {
                ("find-pkg-share", "package")
            };
            return Ok(Value::Text(format!(
                "$({sub} {})",
                words(vec![take(args, key)?])?
            )));
        }
        "launch.conditions.IfCondition" | "launch.conditions.UnlessCondition" => {
            let key = if name.ends_with(".IfCondition") {
                "if"
            } else {
                "unless"
            };
            return Ok(Value::Condition(
                key.into(),
                take(args, "predicate_expression")?.text()?,
            ));
        }
        "launch.actions.DeclareLaunchArgument" | "launch.actions.DeclareBooleanLaunchArgument" => {
            let tag = if name.ends_with(".DeclareLaunchArgument") {
                "arg"
            } else {
                "bool_arg"
            };
            (
                tag,
                &[
                    ("name", "name"),
                    ("default_value", "default"),
                    ("description", "description"),
                ],
            )
        }
        "launch.actions.IncludeLaunchDescription" => {
            ("include", &[("launch_description_source", "file")])
        }
        "launch.actions.GroupAction" => (
            "group",
            &[("scoped", "scoped"), ("forwarding", "forwarding")],
        ),
        "launch.actions.TimerAction" => ("timer", &[("period", "period")]),
        "launch.actions.LogInfo" => ("log_info", &[("msg", "message")]),
        "launch.actions.SetLaunchConfiguration" => ("let", &[("name", "name"), ("value", "value")]),
        "launch.actions.SetEnvironmentVariable" => {
            ("set_env", &[("name", "name"), ("value", "value")])
        }
        "launch_ros.actions.PushROSNamespace" | "launch_ros.actions.PushRosNamespace" => {
            ("push_ros_namespace", &[("namespace", "namespace")])
        }
        "launch_ros.descriptions.ComposableNode" => (
            "composable_node",
            &[
                ("package", "pkg"),
                ("plugin", "plugin"),
                ("name", "name"),
                ("namespace", "namespace"),
            ],
        ),
        "launch_ros.actions.LoadComposableNodes" => {
            ("load_composable_node", &[("target_container", "target")])
        }
        "launch_ros.actions.Node" | "launch_ros.actions.ComposableNodeContainer" => (
            if name.ends_with(".Node") {
                "node"
            } else {
                "node_container"
            },
            &[
                ("package", "pkg"),
                ("executable", "exec"),
                ("name", "name"),
                ("namespace", "namespace"),
            ],
        ),
        "launch.actions.ExecuteProcess" => ("executable", &[("name", "name"), ("shell", "shell")]),
        _ => bail!("unsupported Python call '{name}'"),
    };
    let mut e = Entity {
        tag: tag.into(),
        line: Some(line),
        ..Entity::default()
    };
    for &(key, dest) in fields {
        if let Some(v) = args.remove(key) {
            if dest == "target"
                && let Value::List(parts) = v
            {
                let target = match parts.as_slice() {
                    // An explicit (namespace, '/', name) tuple already includes
                    // the namespace. Avoid applying PushROSNamespace twice.
                    [ns, Value::Literal(sep), node] if sep == "/" => {
                        join_path(vec![Value::Literal("/".into()), ns.clone(), node.clone()])?
                            .text()?
                    }
                    _ => format!("$(string-join '' {})", words(parts)?),
                };
                e.attrs.insert(dest.into(), target);
                continue;
            }
            e.attrs.insert(dest.into(), v.text()?);
        }
    }
    if let Some(condition) = args.remove("condition") {
        let Value::Condition(key, value) = condition else {
            bail!("expected IfCondition or UnlessCondition")
        };
        e.attrs.insert(key, value);
    }
    if matches!(tag, "node_container" | "load_composable_node") {
        if let Some(descriptions) = args.remove("composable_node_descriptions") {
            e.children = descriptions.actions()?;
            ensure!(
                e.children.iter().all(|c| c.tag == "composable_node"),
                "expected ComposableNode descriptions"
            );
        } else {
            ensure!(
                tag == "node_container",
                "missing composable_node_descriptions"
            );
        }
    }
    match tag {
        "timer" | "group" => e.children = take(args, "actions")?.actions()?,
        "arg" => {
            if let Some(choices) = args.remove("choices") {
                for choice in choices.list()? {
                    e.children
                        .push(child("choice", [("value", choice.text()?)]));
                }
            }
        }
        "include" => {
            if let Some(inputs) = args.remove("launch_arguments") {
                let Value::Dict(entries) = inputs else {
                    bail!("expected launch_arguments as dictionary items")
                };
                for (k, v) in entries {
                    e.children
                        .push(child("arg", [("name", k), ("value", v.text()?)]));
                }
            }
        }
        "node" | "node_container" | "composable_node" | "executable" => {
            for key in [
                "cwd",
                "output",
                "respawn",
                "respawn_delay",
                "respawn_max_retries",
            ] {
                if let Some(value) = args.remove(key) {
                    e.attrs.insert(key.into(), value.text()?);
                }
            }
            if tag == "executable" {
                e.attrs
                    .insert("cmd".into(), words(take(args, "cmd")?.list()?)?);
            } else {
                for (key, dest) in [("arguments", "args"), ("ros_arguments", "ros_args")] {
                    if let Some(v) = args.remove(key) {
                        e.attrs.insert(dest.into(), words(v.list()?)?);
                    }
                }
                if let Some(remaps) = args.remove("remappings") {
                    for pair in remaps.list()? {
                        let [from, to]: [Value; 2] = pair
                            .list()?
                            .try_into()
                            .ok()
                            .context("expected a remap pair")?;
                        e.children
                            .push(child("remap", [("from", from.text()?), ("to", to.text()?)]));
                    }
                }
                if let Some(params) = args.remove("parameters") {
                    for item in params.list()? {
                        match item {
                            Value::Dict(entries) => {
                                for (k, v) in entries {
                                    let value = if tag == "composable_node"
                                        || matches!(v, Value::List(_))
                                    {
                                        v.parameter()?
                                    } else {
                                        v.text()?
                                    };
                                    e.children
                                        .push(child("param", [("name", k), ("value", value)]));
                                }
                            }
                            Value::ParameterFile(file) => e.children.push(file),
                            Value::Text(path) | Value::Literal(path) => {
                                e.children.push(child("param", [("from", path)]))
                            }
                            _ => bail!("expected a parameter dictionary or file"),
                        }
                    }
                }
                if tag == "composable_node"
                    && let Some(extras) = args.remove("extra_arguments")
                {
                    for item in extras.list()? {
                        let Value::Dict(entries) = item else {
                            bail!("expected extra_arguments as a list of dictionaries")
                        };
                        for (key, value) in entries {
                            e.children.push(child(
                                "extra_arg",
                                [("name", key), ("value", value.parameter()?)],
                            ));
                        }
                    }
                }
            }
        }
        _ => {}
    }
    Ok(Value::Action(e))
}
