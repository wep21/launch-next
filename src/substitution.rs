//! Tokenize before expansion. Substitution results are data, never shell code.
use crate::packages::{self, Packages};
use anyhow::{Context, Result, bail, ensure};
use std::{
    collections::BTreeMap,
    env,
    iter::Peekable,
    path::{Path, PathBuf},
    str::Chars,
};

pub(crate) type Environment = BTreeMap<String, Option<String>>;

#[derive(Default, Clone)]
pub(crate) struct Scope {
    pub vars: BTreeMap<String, String>,
    pub env: Environment,
    pub namespace: String,
    pub ros: Vec<String>,
}

impl Scope {
    pub fn environment(&self, key: &str) -> Option<String> {
        self.env
            .get(key)
            .cloned()
            .unwrap_or_else(|| env::var(key).ok())
    }

    pub fn ament(&self) -> String {
        self.environment("AMENT_PREFIX_PATH").unwrap_or_default()
    }

    pub fn eval(&self, raw: &str, file: &Path, packages: &Packages) -> Result<String> {
        if !raw.contains("$(") {
            return Ok(raw.into());
        }
        let words = parse(&mut raw.chars().peekable(), true, 0)?;
        Resolver {
            scope: self,
            file,
            packages,
        }
        .word(&words[0])
    }

    pub fn argv(&self, raw: &str, file: &Path, packages: &Packages) -> Result<Vec<String>> {
        let words = parse(&mut raw.chars().peekable(), false, 0)?;
        let r = Resolver {
            scope: self,
            file,
            packages,
        };
        words.iter().map(|w| r.word(w)).collect()
    }
}

pub(crate) fn boolean(s: &str) -> Result<bool> {
    match s.trim().to_ascii_lowercase().as_str() {
        "true" | "1" => Ok(true),
        "false" | "0" => Ok(false),
        _ => bail!("expected true/false or 1/0, got '{s}'"),
    }
}

type Word = Vec<Piece>;
enum Piece {
    Text(String),
    Call(Vec<Word>),
}

fn flush(word: &mut Word, text: &mut String) {
    if !text.is_empty() {
        word.push(Piece::Text(std::mem::take(text)));
    }
}

// Scalar attributes keep whitespace and quotes. Commands and substitution
// arguments split on unquoted whitespace. Preserve even a quoted empty word.
fn parse(chars: &mut Peekable<Chars<'_>>, scalar: bool, depth: usize) -> Result<Vec<Word>> {
    ensure!(depth < 64, "substitutions nested too deeply");
    let mut words = Vec::new();
    let mut word = Vec::new();
    let mut text = String::new();
    let mut quote = None;
    let mut started = scalar;
    let mut closed = false;
    while let Some(ch) = chars.next() {
        match ch {
            '\\' if !scalar || chars.peek() == Some(&'$') => {
                text.push(chars.next().context("unfinished escape")?);
            }
            '$' if chars.peek() == Some(&'(') => {
                chars.next();
                flush(&mut word, &mut text);
                word.push(Piece::Call(parse(chars, false, depth + 1)?));
            }
            '\'' | '"' if !scalar && quote.is_none() => quote = Some(ch),
            _ if quote == Some(ch) => quote = None,
            ')' if depth != 0 && quote.is_none() => {
                closed = true;
                break;
            }
            _ if !scalar && quote.is_none() && ch.is_whitespace() => {
                if started {
                    flush(&mut word, &mut text);
                    words.push(std::mem::take(&mut word));
                    started = false;
                }
                continue;
            }
            _ => text.push(ch),
        }
        started = true;
    }
    ensure!(quote.is_none(), "unterminated quote");
    ensure!(depth == 0 || closed, "unterminated substitution");
    if started {
        flush(&mut word, &mut text);
        words.push(word);
    }
    Ok(words)
}

struct Resolver<'a> {
    file: &'a Path,
    packages: &'a Packages,
    scope: &'a Scope,
}

impl Resolver<'_> {
    fn word(&self, parts: &Word) -> Result<String> {
        let mut result = String::new();
        for piece in parts {
            match piece {
                Piece::Text(t) => result.push_str(t),
                Piece::Call(call) => result.push_str(&self.call(call)?),
            }
            ensure!(result.len() <= 1_048_576, "expanded value exceeds 1 MiB");
        }
        Ok(result)
    }

    fn call(&self, words: &[Word]) -> Result<String> {
        let (head, args) = words.split_first().context("empty substitution")?;
        let [Piece::Text(name)] = head.as_slice() else {
            bail!("expected a substitution name")
        };
        let n = args.len();
        let arg = |i: usize| self.word(&args[i]);
        let path = |p: PathBuf| p.display().to_string();
        let flag = |i| boolean(&arg(i)?);
        let scope = self.scope;
        Ok(match (name.as_str(), n) {
            ("dirname", 0) => self.file.parent().unwrap().display().to_string(),
            ("filename", 0) => self.file.display().to_string(),
            ("var", 1) => {
                let key = arg(0)?;
                scope
                    .vars
                    .get(&key)
                    .cloned()
                    .with_context(|| format!("unknown launch variable '{key}'"))?
            }
            ("env", 1 | 2) => {
                let key = arg(0)?;
                match scope.environment(&key) {
                    Some(value) => value,
                    None if n == 2 => arg(1)?,
                    None => bail!("unset environment variable '{key}'"),
                }
            }
            ("if", 2 | 3) => {
                if flag(0)? {
                    arg(1)?
                } else if n == 3 {
                    arg(2)?
                } else {
                    String::new()
                }
            }
            ("equals", 2) => (arg(0)? == arg(1)?).to_string(),
            ("config-as-bool", 1) => matches!(
                arg(0)?.trim().to_ascii_lowercase().as_str(),
                "true" | "1" | "yes" | "on"
            )
            .to_string(),
            ("not-equals", 2) => (arg(0)? != arg(1)?).to_string(),
            ("not", 1) => (!flag(0)?).to_string(),
            ("and", 2) | ("all", 1..) => {
                for i in 0..n {
                    if !flag(i)? {
                        return Ok("false".into());
                    }
                }
                "true".into()
            }
            ("or", 2) | ("any", 1..) => {
                for i in 0..n {
                    if flag(i)? {
                        return Ok("true".into());
                    }
                }
                "false".into()
            }
            ("path-join", 1..) => path((0..n).map(arg).collect::<Result<PathBuf>>()?),
            ("string-join", 2..) => (1..n).map(arg).collect::<Result<Vec<_>>>()?.join(&arg(0)?),
            ("find-pkg-share", 1) => path(self.packages.share(&arg(0)?, &scope.ament())?),
            ("find-pkg-prefix", 1) => path(self.packages.prefix(&arg(0)?, &scope.ament())?),
            ("exec-in-pkg", 2) => path(self.packages.executable(
                &arg(1)?,
                &arg(0)?,
                &scope.ament(),
            )?),
            ("find-exec", 1) => path(packages::program(
                &arg(0)?,
                &scope.environment("PATH").unwrap_or_default(),
                &env::current_dir()?,
            )?),
            ("eval" | "command", _) => {
                bail!("$({name} ...) is disabled: planning never executes code")
            }
            _ => bail!("unsupported substitution or arity: $({name} ...) with {n} arguments"),
        })
    }
}
