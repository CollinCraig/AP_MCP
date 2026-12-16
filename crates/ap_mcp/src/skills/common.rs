//! Helpers shared by the skills.

use std::time::Duration;

use ap_mcp_core::{
    GlobalPosition, HomePosition, LocalPosition, SkillContext, SkillError, SkillOutput,
    VehicleSelector, VehicleState,
};
use ap_mcp_mavlink::MAX_PARAM_NAME_LEN;
use schemars::JsonSchema;
use serde::Deserialize;
use serde_json::json;

/// A reading older than this is pointed out in the summary.
const OLD_READING_S: f32 = 5.0;
/// How often the vehicle's state is looked at while waiting for it to change.
const POLL_PERIOD: Duration = Duration::from_millis(200);
/// How long a change that should be immediate, such as arming, is waited for.
pub(crate) const SETTLE_WAIT: Duration = Duration::from_secs(5);
/// A position older than this is too old to check a movement against.
pub(crate) const MAX_POSITION_AGE_S: f32 = 3.0;
/// A home older than this is too old to check the distance limit against. The
/// server asks for home once a second, so this allows for several lost reports.
pub(crate) const MAX_HOME_AGE_S: f32 = 5.0;
/// A height counts as reached inside this distance.
pub(crate) const ALTITUDE_TOLERANCE_M: f32 = 1.0;
/// The mode in which the vehicle flies the stored mission.
pub(crate) const AUTO: &str = "AUTO";
/// Metres in one degree of latitude.
const METRES_PER_DEGREE: f64 = 111_319.5;

/// Arguments for the skills that only need to know which vehicle.
#[derive(Debug, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct VehicleArgs {
    /// MAVLink system ID of the vehicle. Leave out when only one is connected.
    pub system_id: Option<u8>,
}

pub(crate) fn invalid_args(tool: &str, reason: String) -> SkillError {
    SkillError::InvalidArgs {
        tool: tool.to_owned(),
        reason,
    }
}

pub(crate) fn refused(tool: &str, reason: impl Into<String>) -> SkillError {
    SkillError::Refused {
        tool: tool.to_owned(),
        reason: reason.into(),
    }
}

/// Tidies a parameter name the way the vehicle spells it.
pub(crate) fn tidy_name(tool: &str, name: &str) -> Result<String, SkillError> {
    let name = name.trim().to_ascii_uppercase();
    if name.is_empty() || name.len() > MAX_PARAM_NAME_LEN {
        return Err(invalid_args(
            tool,
            format!("name must be 1 to {MAX_PARAM_NAME_LEN} characters, got '{name}'"),
        ));
    }
    Ok(name)
}

/// The number of results a tool was asked for, `default` when none was
/// given, refused unless it is from 1 to `max`.
pub(crate) fn result_limit(
    tool: &str,
    asked: Option<u32>,
    default: u32,
    max: u32,
) -> Result<usize, SkillError> {
    let limit = asked.unwrap_or(default);
    if !(1..=max).contains(&limit) {
        return Err(invalid_args(
            tool,
            format!("limit must be from 1 to {max}, got {limit}"),
        ));
    }
    Ok(limit as usize)
}

pub(crate) fn to_data<T: serde::Serialize>(
    tool: &str,
    value: &T,
) -> Result<serde_json::Value, SkillError> {
    serde_json::to_value(value)
        .map_err(|e| invalid_args(tool, format!("the result could not be encoded: {e}")))
}

/// The vehicle's state in one line.
pub(crate) fn state_summary(state: &VehicleState) -> String {
    let mut parts = vec![
        format!("{:?}", state.kind),
        state.mode.clone(),
        if state.armed { "armed" } else { "disarmed" }.to_owned(),
    ];
    if let Some(global) = &state.global {
        let mut part = format!("{:.1} m above home", global.alt_rel_m);
        if global.age_s > OLD_READING_S {
            part.push_str(&format!(" (position {:.1} s old)", global.age_s));
        }
        parts.push(part);
    }
    let line = parts.join(", ");
    if state.link_ok {
        format!("{line}, link ok")
    } else {
        format!(
            "STALE (no heartbeat for {:.1} s): {line}",
            state.heartbeat_age_s
        )
    }
}

/// Refuses to act on state from a vehicle that has stopped being heard.
pub(crate) fn require_live(tool: &str, state: &VehicleState) -> Result<(), SkillError> {
    if state.link_ok {
        return Ok(());
    }
    Err(refused(
        tool,
        format!(
            "there has been no heartbeat from the vehicle for {:.0} s, so its state is not known",
            state.heartbeat_age_s
        ),
    ))
}

/// Refuses a reading too old to check a movement against.
pub(crate) fn require_recent(tool: &str, what: &str, age_s: f32) -> Result<(), SkillError> {
    if age_s <= MAX_POSITION_AGE_S {
        return Ok(());
    }
    Err(refused(
        tool,
        format!("the vehicle's {what} is {age_s:.0} s old, too old to check this against"),
    ))
}

/// The vehicle's position, when it has one that is recent enough to check
/// a movement against.
pub(crate) fn recent_position<'a>(
    tool: &str,
    state: &'a VehicleState,
) -> Result<(&'a GlobalPosition, &'a LocalPosition), SkillError> {
    require_live(tool, state)?;
    let (Some(global), Some(local)) = (&state.global, &state.local) else {
        return Err(refused(tool, "the vehicle has no position estimate yet"));
    };
    require_recent(tool, "position", global.age_s.max(local.age_s))?;
    Ok((global, local))
}

/// The result of a skill that changed the vehicle: what happened, then the
/// state measured afterwards, so the model never has to assume the outcome.
pub(crate) fn outcome(
    tool: &str,
    headline: &str,
    state: &VehicleState,
) -> Result<SkillOutput, SkillError> {
    Ok(SkillOutput {
        summary: format!("{headline}. Now: {}", state_summary(state)),
        data: json!({ "state": to_data(tool, state)? }),
    })
}

/// Reads the vehicle's state until `accept` is satisfied or `patience` runs
/// out. Returns the last state read and whether it was accepted.
pub(crate) async fn wait_for_state(
    ctx: &SkillContext,
    vehicle: VehicleSelector,
    patience: Duration,
    accept: impl Fn(&VehicleState) -> bool,
) -> Result<(VehicleState, bool), SkillError> {
    let deadline = tokio::time::Instant::now() + patience;
    loop {
        let state = ctx.backend.state(vehicle).await?;
        if accept(&state) {
            return Ok((state, true));
        }
        if tokio::time::Instant::now() >= deadline {
            return Ok((state, false));
        }
        tokio::time::sleep(POLL_PERIOD).await;
    }
}

/// Checks a target against the server's distance limit, which is measured
/// from home. The target is `step_north_m` and `step_east_m` metres north and
/// east of the latitude and longitude `point`, and `margin_m` (a loiter radius) is added to its distance.
/// Refused when there is a limit and the vehicle's home is not known or out of date.
pub(crate) fn check_distance_from_home(
    ctx: &SkillContext,
    tool: &str,
    state: &VehicleState,
    point: (f64, f64),
    (step_north_m, step_east_m): (f32, f32),
    margin_m: f32,
) -> Result<(), SkillError> {
    let limited = ctx.safety.limits.max_distance_m.is_some();
    let (north_m, east_m) = match &state.home {
        Some(home) if limited && !home_is_current(home) => {
            return Err(refused(
                tool,
                format!(
                    "the vehicle's home position was last reported {:.0} s ago, so the \
                     distance limit cannot be checked",
                    home.age_s
                ),
            ));
        }
        Some(home) => offset_m((home.lat_deg, home.lon_deg), point),
        None if limited => {
            return Err(refused(
                tool,
                "the vehicle has not reported its home position yet, so the distance limit \
                 cannot be checked",
            ));
        }
        // With no limit, only the check that the distance is a number applies.
        None => (0.0, 0.0),
    };
    let distance_m = (north_m + step_north_m).hypot(east_m + step_east_m) + margin_m;
    ctx.safety.check_distance(tool, distance_m)
}

/// Whether home is recent enough to check the distance limit against. An age that
/// is not a number is not.
pub(crate) fn home_is_current(home: &HomePosition) -> bool {
    home.age_s <= MAX_HOME_AGE_S
}

/// Metres north and east from one latitude and longitude to another (flat-earth).
pub(crate) fn offset_m(from: (f64, f64), to: (f64, f64)) -> (f32, f32) {
    // Go the short way round when the points are on either side of 180 degrees.
    let east_deg = (to.1 - from.1 + 180.0).rem_euclid(360.0) - 180.0;
    let to = (to.0, from.1 + east_deg);
    let north_m = (to.0 - from.0) * METRES_PER_DEGREE;
    let east_m = (to.1 - from.1) * METRES_PER_DEGREE * from.0.to_radians().cos();
    (north_m as f32, east_m as f32)
}

#[cfg(test)]
pub(crate) mod testing {
    use std::sync::Arc;
    use std::time::Duration;

    use ap_mcp_core::{
        FakeBackend, GlobalPosition, HomePosition, Limits, Profile, Safety, SkillContext,
        SkillError, SkillOutput,
    };
    use serde_json::Value;

    use crate::param_docs::{ParamDocs, tests::sample};
    use crate::skills::builtin_registry;

    /// A home `south_m` metres south of the given position.
    pub(crate) fn home_south_of(global: &GlobalPosition, south_m: f32) -> HomePosition {
        HomePosition {
            lat_deg: global.lat_deg - f64::from(south_m) / super::METRES_PER_DEGREE,
            lon_deg: global.lon_deg,
            age_s: 0.0,
        }
    }

    /// Every tool, with every optional restriction switched on.
    pub(crate) fn flight() -> Safety {
        Safety {
            profile: Profile::Flight,
            simulators_only: true,
            autonomous_modes_only: true,
            protect_parameters: true,
            limits: Limits {
                max_altitude_m: Some(30.0),
                max_distance_m: Some(200.0),
                max_speed_m_s: Some(10.0),
            },
        }
    }

    /// The read-only profile.
    pub(crate) fn readonly() -> Safety {
        Safety {
            profile: Profile::Readonly,
            ..Safety::default()
        }
    }

    /// Calls a built-in tool on a fake vehicle without waiting for movement.
    pub(crate) async fn call_with(
        backend: &FakeBackend,
        safety: Safety,
        tool: &str,
        args: Value,
    ) -> Result<SkillOutput, SkillError> {
        call_with_docs(backend, safety, ParamDocs::fixed(sample()), tool, args).await
    }

    /// As [`call_with`], with the parameter documentation given.
    pub(crate) async fn call_with_docs(
        backend: &FakeBackend,
        safety: Safety,
        docs: ParamDocs,
        tool: &str,
        args: Value,
    ) -> Result<SkillOutput, SkillError> {
        let ctx = SkillContext {
            backend: Arc::new(backend.clone()),
            safety,
            motion_wait: Duration::ZERO,
        };
        builtin_registry(Arc::new(docs))
            .unwrap()
            .call(tool, &ctx, args)
            .await
    }

    /// Calls a tool in the read-only profile.
    pub(crate) async fn read_only(
        backend: &FakeBackend,
        tool: &str,
        args: Value,
    ) -> Result<SkillOutput, SkillError> {
        call_with(backend, readonly(), tool, args).await
    }

    /// Calls a tool in the flight profile.
    pub(crate) async fn fly(
        backend: &FakeBackend,
        tool: &str,
        args: Value,
    ) -> Result<SkillOutput, SkillError> {
        call_with(backend, flight(), tool, args).await
    }
}

#[cfg(test)]
mod tests {
    use std::sync::Arc;

    use ap_mcp_core::FakeBackend;

    use super::testing::flight;
    use super::*;

    #[test]
    fn offsets_are_in_metres_north_and_east() {
        let home = (-35.363_262, 149.165_237);
        let (north, east) = offset_m(home, (home.0 + 0.001, home.1));
        assert!(
            (north - 111.3).abs() < 0.1 && east.abs() < 0.01,
            "{north} {east}"
        );
        let (north, east) = offset_m(home, (home.0, home.1 + 0.001));
        assert!(
            north.abs() < 0.01 && (east - 90.8).abs() < 0.1,
            "{north} {east}"
        );
    }

    #[test]
    fn offsets_go_the_short_way_across_180_degrees() {
        // 0.002 degrees of longitude apart on the equator, about 223 m.
        let (west, east) = ((0.0, 179.999), (0.0, -179.999));
        let (north_m, east_m) = offset_m(west, east);
        assert!(
            north_m.abs() < 0.01 && (east_m - 222.6).abs() < 0.1,
            "{north_m} {east_m}"
        );
        let (north_m, east_m) = offset_m(east, west);
        assert!(
            north_m.abs() < 0.01 && (east_m + 222.6).abs() < 0.1,
            "{north_m} {east_m}"
        );
        // A longitude that is not a number still gives a distance that is not one.
        assert!(offset_m(west, (0.0, f64::NAN)).1.is_nan());
    }

    #[test]
    fn the_distance_from_home_is_measured_the_short_way_across_180_degrees() {
        let ctx = SkillContext {
            backend: Arc::new(FakeBackend::new()),
            safety: flight(),
            motion_wait: Duration::ZERO,
        };
        let mut state = FakeBackend::default_state();
        state.home = Some(HomePosition {
            lat_deg: 0.0,
            lon_deg: 179.999,
            age_s: 0.0,
        });
        // About 167 m from home across 180 degrees, inside the 200 m limit.
        let across = (0.0, -179.9995);
        assert!(check_distance_from_home(&ctx, "goto", &state, across, (0.0, 0.0), 0.0).is_ok());
        // About 223 m from home across 180 degrees, beyond it.
        let beyond = (0.0, -179.999);
        let refusal = check_distance_from_home(&ctx, "goto", &state, beyond, (0.0, 0.0), 0.0)
            .unwrap_err()
            .to_string();
        assert!(refusal.contains("223 m from home"), "{refusal}");
    }
}
