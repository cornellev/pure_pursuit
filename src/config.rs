use crate::unit;


// TODO: tune
pub const LOOKAHEAD : unit::Unit = unit::Unit::new(
    2.3, 
    unit::UnitType::Meters
);

pub const WHEELBASE : unit::Unit = unit::Unit::new(
    0.660, 
    unit::UnitType::Meters
);

pub const DEFAULT_SPEED : unit::Unit = unit::Unit::new(
    1.0,
    unit::UnitType::Meters
); // in m/s

pub const TRAJECTORY_KEY : &str = "cev/planning/local_path";
pub const ACKERMANN_KEY : &str = "cev/commands/control";
pub const POSE_KEY : &str = "cev/localization/pose";

// Maximum safe operating angle on merceves.
pub const MAX_STEERING_ANGLE: f64 = 11.0_f64.to_radians();

pub const MAX_CAR_SPEED : f64 = 2.0; // in m/s

fn hardware() -> Option<&'static cev_config::Hardware> {
    use std::sync::OnceLock;
    static HW: OnceLock<Option<cev_config::Hardware>> = OnceLock::new();
    HW.get_or_init(cev_config::Hardware::from_env).as_ref()
}

pub fn wheelbase_m() -> f64 {
    hardware().map(|h| h.wheelbase_m).unwrap_or(WHEELBASE.to_meters())
}

pub fn max_steering_rad() -> f64 {
    hardware().map(|h| h.max_steering_rad()).unwrap_or(MAX_STEERING_ANGLE)
}