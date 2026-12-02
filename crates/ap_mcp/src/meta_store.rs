// SPDX-License-Identifier: GPL-3.0-or-later
//! Finds, downloads, caches and loads ArduPilot parameter metadata.

use ap_link::Metadata;
use std::collections::HashMap;
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex};
use std::time::{Duration, SystemTime};

const MAX_CACHE_AGE: Duration = Duration::from_secs(7 * 24 * 3600);

/// Maps a MAV_TYPE name to the firmware directory used by the autotest server.
pub fn firmware_for_mav_type(mav_type: &str) -> Option<&'static str> {
    Some(match mav_type {
        "MAV_TYPE_QUADROTOR"
        | "MAV_TYPE_HEXAROTOR"
        | "MAV_TYPE_OCTOROTOR"
        | "MAV_TYPE_TRICOPTER"
        | "MAV_TYPE_COAXIAL"
        | "MAV_TYPE_HELICOPTER"
        | "MAV_TYPE_DODECAROTOR"
        | "MAV_TYPE_DECAROTOR" => "ArduCopter",
        "MAV_TYPE_FIXED_WING"
        | "MAV_TYPE_VTOL_TAILSITTER_DUOROTOR"
        | "MAV_TYPE_VTOL_TAILSITTER_QUADROTOR"
        | "MAV_TYPE_VTOL_TILTROTOR"
        | "MAV_TYPE_VTOL_FIXEDROTOR"
        | "MAV_TYPE_VTOL_TAILSITTER" => "ArduPlane",
        "MAV_TYPE_GROUND_ROVER" | "MAV_TYPE_SURFACE_BOAT" => "Rover",
        "MAV_TYPE_SUBMARINE" => "ArduSub",
        "MAV_TYPE_ANTENNA_TRACKER" => "AntennaTracker",
        "MAV_TYPE_AIRSHIP" => "Blimp",
        _ => return None,
    })
}

/// Normalises a user-supplied firmware name ("copter", "ArduPlane", ...).
pub fn normalize_firmware(name: &str) -> Option<&'static str> {
    Some(match name.to_ascii_lowercase().as_str() {
        "copter" | "arducopter" | "heli" => "ArduCopter",
        "plane" | "arduplane" | "quadplane" => "ArduPlane",
        "rover" | "apmrover2" | "ardurover" | "boat" => "Rover",
        "sub" | "ardusub" => "ArduSub",
        "tracker" | "antennatracker" => "AntennaTracker",
        "blimp" => "Blimp",
        _ => return None,
    })
}

/// Loads metadata on demand and keeps it in memory.
pub struct MetaStore {
    override_path: Option<PathBuf>,
    loaded: Mutex<HashMap<&'static str, Arc<Metadata>>>,
}

impl MetaStore {
    /// `override_path` may be a pdef.json file or a directory containing
    /// `<Firmware>.apm.pdef.json` or `<Firmware>/apm.pdef.json`.
    pub fn new(override_path: Option<PathBuf>) -> Self {
        Self {
            override_path,
            loaded: Mutex::new(HashMap::new()),
        }
    }

    /// Returns the metadata for a firmware, loading it if needed.
    pub async fn get(&self, firmware: &'static str) -> Result<Arc<Metadata>, String> {
        if let Some(m) = self.loaded.lock().unwrap().get(firmware) {
            return Ok(m.clone());
        }
        let ov = self.override_path.clone();
        let m = tokio::task::spawn_blocking(move || load(firmware, ov.as_deref()))
            .await
            .map_err(|e| e.to_string())??;
        let m = Arc::new(m);
        self.loaded.lock().unwrap().insert(firmware, m.clone());
        Ok(m)
    }
}

fn parse(json: &str, from: &str) -> Result<Metadata, String> {
    let m = Metadata::from_json(json).map_err(|e| format!("bad metadata in {from}: {e}"))?;
    if m.is_empty() {
        return Err(format!("no parameters found in {from}"));
    }
    Ok(m)
}

fn load(firmware: &str, override_path: Option<&Path>) -> Result<Metadata, String> {
    if let Some(p) = override_path {
        let candidates = if p.is_dir() {
            vec![
                p.join(format!("{firmware}.apm.pdef.json")),
                p.join(firmware).join("apm.pdef.json"),
            ]
        } else {
            vec![p.to_path_buf()]
        };
        for c in &candidates {
            if let Ok(text) = std::fs::read_to_string(c) {
                return parse(&text, &c.display().to_string());
            }
        }
        return Err(format!("no metadata for {firmware} under {}", p.display()));
    }

    let cache_file = dirs::cache_dir().map(|d| {
        d.join("ap_mcp")
            .join("params")
            .join(format!("{firmware}.apm.pdef.json"))
    });
    let fresh = cache_file.as_ref().is_some_and(|f| {
        std::fs::metadata(f)
            .and_then(|m| m.modified())
            .ok()
            .and_then(|t| SystemTime::now().duration_since(t).ok())
            .is_some_and(|age| age < MAX_CACHE_AGE)
    });
    if fresh {
        if let Some(f) = &cache_file {
            if let Ok(text) = std::fs::read_to_string(f) {
                if let Ok(m) = parse(&text, &f.display().to_string()) {
                    return Ok(m);
                }
            }
        }
    }

    let url = format!("https://autotest.ardupilot.org/Parameters/{firmware}/apm.pdef.json");
    let downloaded = download(&url).and_then(|text| parse(&text, &url).map(|m| (text, m)));
    match downloaded {
        Ok((text, m)) => {
            if let Some(f) = &cache_file {
                if let Some(dir) = f.parent() {
                    let _ = std::fs::create_dir_all(dir);
                }
                let _ = std::fs::write(f, text);
            }
            Ok(m)
        }
        Err(e) => {
            // Fall back to a stale cache rather than failing while offline.
            if let Some(f) = &cache_file {
                if let Ok(text) = std::fs::read_to_string(f) {
                    tracing::warn!("using stale parameter metadata cache ({e})");
                    return parse(&text, &f.display().to_string());
                }
            }
            Err(format!(
                "could not get parameter metadata for {firmware}: {e}"
            ))
        }
    }
}

fn download(url: &str) -> Result<String, String> {
    let agent: ureq::Agent = ureq::Agent::config_builder()
        .timeout_global(Some(Duration::from_secs(30)))
        .build()
        .into();
    let mut resp = agent.get(url).call().map_err(|e| e.to_string())?;
    resp.body_mut()
        .with_config()
        .limit(32 * 1024 * 1024)
        .read_to_string()
        .map_err(|e| e.to_string())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn firmware_names() {
        assert_eq!(
            firmware_for_mav_type("MAV_TYPE_QUADROTOR"),
            Some("ArduCopter")
        );
        assert_eq!(
            firmware_for_mav_type("MAV_TYPE_FIXED_WING"),
            Some("ArduPlane")
        );
        assert_eq!(firmware_for_mav_type("MAV_TYPE_GCS"), None);
        assert_eq!(normalize_firmware("Plane"), Some("ArduPlane"));
    }
}
