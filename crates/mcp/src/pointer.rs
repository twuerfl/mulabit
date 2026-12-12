//! JSON Pointer (RFC 6901) edits on a project document: the `add`,
//! `remove` and `replace` operations of JSON Patch (RFC 6902).

use serde_json::Value;

/// Reference tokens of a pointer ("" = the whole document).
fn tokens(pointer: &str) -> Result<Vec<String>, String> {
    if pointer.is_empty() {
        return Ok(Vec::new());
    }
    let Some(rest) = pointer.strip_prefix('/') else {
        return Err(format!("JSON pointer must start with '/': {pointer}"));
    };
    Ok(rest
        .split('/')
        .map(|t| t.replace("~1", "/").replace("~0", "~"))
        .collect())
}

/// Index of an existing array element.
fn index(token: &str, len: usize, pointer: &str) -> Result<usize, String> {
    match token.parse::<usize>() {
        Ok(i) if i < len && (token == "0" || !token.starts_with('0')) => Ok(i),
        _ => Err(format!(
            "{pointer}: no array element {token} (length {len})"
        )),
    }
}

/// The parent container of the pointer's target and the last token.
fn parent<'a>(document: &'a mut Value, pointer: &str) -> Result<(&'a mut Value, String), String> {
    let mut tokens = tokens(pointer)?;
    let Some(last) = tokens.pop() else {
        return Err("the whole document cannot be edited; point to a field".to_string());
    };
    let mut target = document;
    for token in &tokens {
        target = match target {
            Value::Object(map) => map
                .get_mut(token)
                .ok_or_else(|| format!("{pointer}: no field {token}"))?,
            Value::Array(items) => {
                let i = index(token, items.len(), pointer)?;
                &mut items[i]
            }
            _ => {
                return Err(format!(
                    "{pointer}: {token} is not inside an object or array"
                ))
            }
        };
    }
    Ok((target, last))
}

/// An edit operation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Op {
    /// Set an object field (new or existing), insert into an array
    /// (index or "-" = append).
    Add,
    /// Remove a field or array element.
    Remove,
    /// Replace an existing value.
    Replace,
}

impl Op {
    pub fn parse(text: &str) -> Option<Op> {
        match text {
            "add" => Some(Op::Add),
            "remove" => Some(Op::Remove),
            "replace" => Some(Op::Replace),
            _ => None,
        }
    }
}

/// Apply one operation; returns the previous value (None if there was
/// none).
pub fn apply(
    document: &mut Value,
    op: Op,
    pointer: &str,
    value: Option<Value>,
) -> Result<Option<Value>, String> {
    let (parent, last) = parent(document, pointer)?;
    let need = |value: Option<Value>| value.ok_or_else(|| format!("{pointer}: value missing"));
    match parent {
        Value::Object(map) => match op {
            Op::Add => Ok(map.insert(last, need(value)?)),
            Op::Replace => {
                let slot = map
                    .get_mut(&last)
                    .ok_or_else(|| format!("{pointer}: no field {last} to replace"))?;
                Ok(Some(std::mem::replace(slot, need(value)?)))
            }
            Op::Remove => map
                .remove(&last)
                .map(Some)
                .ok_or_else(|| format!("{pointer}: no field {last} to remove")),
        },
        Value::Array(items) => match op {
            Op::Add => {
                let at = if last == "-" {
                    items.len()
                } else {
                    match last.parse::<usize>() {
                        Ok(i) if i <= items.len() => i,
                        _ => return Err(format!("{pointer}: cannot insert at {last}")),
                    }
                };
                items.insert(at, need(value)?);
                Ok(None)
            }
            Op::Replace => {
                let i = index(&last, items.len(), pointer)?;
                Ok(Some(std::mem::replace(&mut items[i], need(value)?)))
            }
            Op::Remove => {
                let i = index(&last, items.len(), pointer)?;
                Ok(Some(items.remove(i)))
            }
        },
        _ => Err(format!("{pointer}: parent is not an object or array")),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    #[test]
    fn add_replace_remove() {
        let mut d = json!({"a": {"b": [1, 2]}, "x~y/z": 1});
        assert_eq!(
            apply(&mut d, Op::Replace, "/a/b/1", Some(json!(5))),
            Ok(Some(json!(2)))
        );
        assert_eq!(apply(&mut d, Op::Add, "/a/b/-", Some(json!(7))), Ok(None));
        assert_eq!(apply(&mut d, Op::Add, "/a/c", Some(json!("n"))), Ok(None));
        assert_eq!(
            apply(&mut d, Op::Remove, "/x~0y~1z", None),
            Ok(Some(json!(1)))
        );
        assert_eq!(d, json!({"a": {"b": [1, 5, 7], "c": "n"}}));
        assert!(apply(&mut d, Op::Replace, "/a/nope", Some(json!(1))).is_err());
        assert!(apply(&mut d, Op::Remove, "/a/b/01", None).is_err());
        assert!(apply(&mut d, Op::Add, "", Some(json!(1))).is_err());
        assert!(apply(&mut d, Op::Add, "a", Some(json!(1))).is_err());
    }
}
