// SPDX-License-Identifier: GPL-3.0-or-later
//! ArduPilot parameter metadata (`apm.pdef.json`, as published by the
//! ArduPilot autotest server and produced by `param_parse.py`).

use serde::Serialize;
use serde_json::Value;
use std::collections::HashMap;

/// Description of one parameter.
#[derive(Debug, Clone, Default, Serialize)]
pub struct ParamMeta {
    /// Full parameter name, e.g. `ATC_ANG_RLL_P`.
    pub name: String,
    /// Short human-readable name.
    pub display_name: String,
    /// What the parameter does.
    pub description: String,
    /// Units, if any.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub units: Option<String>,
    /// Suggested user level (Standard/Advanced).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub user: Option<String>,
    /// Allowed range (low, high), if documented.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub range: Option<(f64, f64)>,
    /// Suggested step size.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub increment: Option<f64>,
    /// Enumerated values: (value, meaning).
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub values: Vec<(f64, String)>,
    /// Bitmask bits: (bit number, meaning).
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub bitmask: Vec<(u32, String)>,
    /// True if the parameter cannot be changed by the user.
    pub read_only: bool,
    /// True if a reboot is needed for a change to take effect.
    pub reboot_required: bool,
}

/// All parameters of one vehicle firmware.
#[derive(Debug, Default)]
pub struct Metadata {
    params: HashMap<String, ParamMeta>,
}

fn num(v: &Value) -> Option<f64> {
    match v {
        Value::Number(n) => n.as_f64(),
        Value::String(s) => s.trim().parse().ok(),
        _ => None,
    }
}

fn truthy(v: Option<&Value>) -> bool {
    match v {
        Some(Value::Bool(b)) => *b,
        Some(Value::String(s)) => s.eq_ignore_ascii_case("true"),
        _ => false,
    }
}

fn text(v: Option<&Value>) -> Option<String> {
    v.and_then(|v| v.as_str()).map(|s| s.to_string())
}

impl Metadata {
    /// Parses the JSON text of an `apm.pdef.json` file.
    pub fn from_json(json: &str) -> Result<Self, serde_json::Error> {
        let root: Value = serde_json::from_str(json)?;
        let mut params = HashMap::new();
        if let Some(groups) = root.as_object() {
            for group in groups.values() {
                let Some(group) = group.as_object() else {
                    continue;
                };
                for (name, p) in group {
                    let Some(p) = p.as_object() else { continue };
                    let range = p
                        .get("Range")
                        .and_then(|r| Some((num(r.get("low")?)?, num(r.get("high")?)?)));
                    let mut values: Vec<(f64, String)> = p
                        .get("Values")
                        .and_then(|v| v.as_object())
                        .map(|m| {
                            m.iter()
                                .filter_map(|(k, v)| {
                                    Some((k.trim().parse().ok()?, v.as_str()?.to_string()))
                                })
                                .collect()
                        })
                        .unwrap_or_default();
                    values.sort_by(|a, b| a.0.total_cmp(&b.0));
                    let mut bitmask: Vec<(u32, String)> = p
                        .get("Bitmask")
                        .and_then(|v| v.as_object())
                        .map(|m| {
                            m.iter()
                                .filter_map(|(k, v)| {
                                    Some((k.trim().parse().ok()?, v.as_str()?.to_string()))
                                })
                                .collect()
                        })
                        .unwrap_or_default();
                    bitmask.sort();
                    params.insert(
                        name.clone(),
                        ParamMeta {
                            name: name.clone(),
                            display_name: text(p.get("DisplayName")).unwrap_or_default(),
                            description: text(p.get("Description")).unwrap_or_default(),
                            units: text(p.get("Units")),
                            user: text(p.get("User")),
                            range,
                            increment: p.get("Increment").and_then(num),
                            values,
                            bitmask,
                            read_only: truthy(p.get("ReadOnly")),
                            reboot_required: truthy(p.get("RebootRequired")),
                        },
                    );
                }
            }
        }
        Ok(Self { params })
    }

    /// Number of parameters described.
    pub fn len(&self) -> usize {
        self.params.len()
    }

    /// True if no parameters are described.
    pub fn is_empty(&self) -> bool {
        self.params.is_empty()
    }

    /// Looks up one parameter by exact (case-insensitive) name.
    pub fn get(&self, name: &str) -> Option<&ParamMeta> {
        self.params
            .get(name)
            .or_else(|| self.params.get(&name.to_ascii_uppercase()))
    }

    /// Searches names, display names and descriptions. Every whitespace-separated
    /// word of `query` must match somewhere (case-insensitive). Name matches rank first.
    pub fn search(&self, query: &str, limit: usize) -> Vec<&ParamMeta> {
        let words: Vec<String> = query
            .split_whitespace()
            .map(|w| w.to_ascii_lowercase())
            .collect();
        if words.is_empty() {
            return Vec::new();
        }
        let mut hits: Vec<(u8, &ParamMeta)> = self
            .params
            .values()
            .filter_map(|p| {
                let name = p.name.to_ascii_lowercase();
                let rest = format!("{} {}", p.display_name, p.description).to_ascii_lowercase();
                if !words.iter().all(|w| name.contains(w) || rest.contains(w)) {
                    return None;
                }
                let rank = if words.iter().all(|w| name.contains(w)) {
                    if name.starts_with(&words[0]) {
                        0
                    } else {
                        1
                    }
                } else {
                    2
                };
                Some((rank, p))
            })
            .collect();
        hits.sort_by(|a, b| a.0.cmp(&b.0).then_with(|| a.1.name.cmp(&b.1.name)));
        hits.into_iter().take(limit).map(|(_, p)| p).collect()
    }

    /// Parameters whose name starts with `prefix` (case-insensitive), sorted by name.
    pub fn with_prefix(&self, prefix: &str) -> Vec<&ParamMeta> {
        let prefix = prefix.to_ascii_uppercase();
        let mut v: Vec<_> = self
            .params
            .values()
            .filter(|p| p.name.starts_with(&prefix))
            .collect();
        v.sort_by(|a, b| a.name.cmp(&b.name));
        v
    }

    /// Checks a proposed value against the documented range and enumeration.
    /// Returns a warning message if it looks wrong.
    pub fn check_value(&self, name: &str, value: f64) -> Option<String> {
        let p = self.get(name)?;
        if p.read_only {
            return Some(format!("{name} is documented as read-only"));
        }
        if !p.values.is_empty()
            && p.bitmask.is_empty()
            && !p.values.iter().any(|(v, _)| (*v - value).abs() < 1e-9)
        {
            let ok: Vec<String> = p.values.iter().map(|(v, d)| format!("{v}={d}")).collect();
            return Some(format!(
                "{value} is not one of the documented values: {}",
                ok.join(", ")
            ));
        }
        if let Some((lo, hi)) = p.range {
            if value < lo || value > hi {
                return Some(format!(
                    "{value} is outside the documented range {lo} to {hi}"
                ));
            }
        }
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const SAMPLE: &str = r#"{
      "ATC_": { "ATC_ANG_RLL_P": { "DisplayName": "Roll axis angle controller P gain",
        "Description": "Converts roll angle error to a desired roll rate",
        "Range": {"low": "3.000", "high": "12.000"}, "Increment": "0.01", "User": "Standard" } },
      "Copter": { "FS_THR_ENABLE": { "DisplayName": "Throttle Failsafe Enable",
        "Description": "Throttle failsafe", "RebootRequired": "True",
        "Values": {"0": "Disabled", "1": "Enabled always RTL", "3": "Enabled always Land"} } },
      "": { "AEROM_ALT_ABORT": { "Description": "x", "DisplayName": "Altitude Abort", "Units": "m" } }
    }"#;

    #[test]
    fn parses_and_searches() {
        let m = Metadata::from_json(SAMPLE).unwrap();
        assert_eq!(m.len(), 3);
        let p = m.get("atc_ang_rll_p").unwrap();
        assert_eq!(p.range, Some((3.0, 12.0)));
        assert!(m.get("FS_THR_ENABLE").unwrap().reboot_required);
        assert_eq!(m.search("failsafe throttle", 5)[0].name, "FS_THR_ENABLE");
        assert_eq!(m.search("roll", 5)[0].name, "ATC_ANG_RLL_P");
        assert_eq!(m.with_prefix("atc_").len(), 1);
    }

    #[test]
    fn checks_values() {
        let m = Metadata::from_json(SAMPLE).unwrap();
        assert!(m.check_value("ATC_ANG_RLL_P", 6.0).is_none());
        assert!(m
            .check_value("ATC_ANG_RLL_P", 50.0)
            .unwrap()
            .contains("outside"));
        assert!(m.check_value("FS_THR_ENABLE", 1.0).is_none());
        assert!(m
            .check_value("FS_THR_ENABLE", 2.0)
            .unwrap()
            .contains("documented values"));
        assert!(m.check_value("UNKNOWN_PARAM", 1.0).is_none());
    }
}
