//! Typed access to the `arguments` object of a tool call; every error
//! names the argument (`arguments.<name>`).

use crate::tools::ToolError;
use serde_json::Value;
use std::path::PathBuf;

/// The arguments of one tool call.
pub struct Args<'a>(pub &'a Value);

fn wrong(name: &str, expected: &str) -> ToolError {
    ToolError::invalid(name, format!("must be {expected}"))
}

impl<'a> Args<'a> {
    pub fn get(&self, name: &str) -> Option<&'a Value> {
        self.0.get(name).filter(|v| !v.is_null())
    }

    pub fn str(&self, name: &str) -> Result<Option<&'a str>, ToolError> {
        match self.get(name) {
            None => Ok(None),
            Some(v) => v.as_str().map(Some).ok_or_else(|| wrong(name, "a string")),
        }
    }

    pub fn required_str(&self, name: &str) -> Result<&'a str, ToolError> {
        self.str(name)?
            .ok_or_else(|| ToolError::invalid(name, "is required".into()))
    }

    pub fn path(&self, name: &str) -> Result<Option<PathBuf>, ToolError> {
        Ok(self.str(name)?.map(PathBuf::from))
    }

    pub fn required_path(&self, name: &str) -> Result<PathBuf, ToolError> {
        Ok(PathBuf::from(self.required_str(name)?))
    }

    pub fn bool(&self, name: &str) -> Result<bool, ToolError> {
        match self.get(name) {
            None => Ok(false),
            Some(v) => v.as_bool().ok_or_else(|| wrong(name, "true or false")),
        }
    }

    pub fn usize(&self, name: &str) -> Result<Option<usize>, ToolError> {
        match self.get(name) {
            None => Ok(None),
            Some(v) => v
                .as_u64()
                .map(|n| Some(n as usize))
                .ok_or_else(|| wrong(name, "a non-negative integer")),
        }
    }

    pub fn number(&self, name: &str) -> Result<Option<f64>, ToolError> {
        match self.get(name) {
            None => Ok(None),
            Some(v) => v.as_f64().map(Some).ok_or_else(|| wrong(name, "a number")),
        }
    }

    pub fn strings(&self, name: &str) -> Result<Vec<String>, ToolError> {
        match self.get(name) {
            None => Ok(Vec::new()),
            Some(Value::Array(items)) => items
                .iter()
                .map(|v| v.as_str().map(str::to_string))
                .collect::<Option<Vec<_>>>()
                .ok_or_else(|| wrong(name, "an array of strings")),
            Some(_) => Err(wrong(name, "an array of strings")),
        }
    }

    /// One of `choices` (default: the first).
    pub fn choice(&self, name: &str, choices: &[&'static str]) -> Result<&'static str, ToolError> {
        match self.str(name)? {
            None => Ok(choices[0]),
            Some(v) => choices
                .iter()
                .find(|c| **c == v)
                .copied()
                .ok_or_else(|| wrong(name, &format!("one of {}", choices.join(", ")))),
        }
    }
}
