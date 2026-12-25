use std::fs;
use std::io::{self, ErrorKind};
use std::path::PathBuf;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct VehicleSetup {
    pub drivetrain: i32,
    pub pops: bool,
    pub limiter: bool,
    pub traction: bool,
    pub quickshift: bool,
    pub rain: bool,
    pub tread_remaining: f32,
    pub water_depth_mm: f32,
    pub body: bool,
    pub transmission: bool,
    pub tires: bool,
    pub turbo_sound: i32,
}

fn config_file() -> io::Result<PathBuf> {
    let base = std::env::var_os("XDG_CONFIG_HOME")
        .or_else(|| {
            std::env::var_os("HOME")
                .map(|home| PathBuf::from(home).join(".config").into_os_string())
        })
        .ok_or_else(|| io::Error::new(ErrorKind::NotFound, "no user config directory"))?;
    Ok(PathBuf::from(base).join("virtual-engine").join("setups"))
}

fn encode(key: &str, setup: VehicleSetup) -> String {
    format!(
        "{key} {} {} {} {} {} {:.6} {:.6} {} {} {} {} {}\n",
        setup.drivetrain,
        setup.pops as u8,
        setup.limiter as u8,
        setup.traction as u8,
        setup.quickshift as u8,
        setup.tread_remaining.clamp(0.0, 1.0),
        setup.water_depth_mm.clamp(0.0, 8.0),
        setup.rain as u8,
        setup.body as u8,
        setup.transmission as u8,
        setup.tires as u8,
        setup.turbo_sound,
    )
}

fn decode(line: &str) -> io::Result<(&str, VehicleSetup)> {
    let invalid = || io::Error::new(ErrorKind::InvalidData, "invalid vehicle setup entry");
    let mut fields = line.split_whitespace();
    let key = fields.next().ok_or_else(invalid)?;
    let mut next = || fields.next().ok_or_else(invalid);
    let drivetrain = next()?.parse().map_err(|_| invalid())?;
    let pops = parse_bool(next()?)?;
    let limiter = parse_bool(next()?)?;
    let traction = parse_bool(next()?)?;
    let quickshift = parse_bool(next()?)?;
    let tread_remaining = next()?.parse().map_err(|_| invalid())?;
    let water_depth_mm = next()?.parse().map_err(|_| invalid())?;
    let rain = parse_bool(next()?)?;
    let body = parse_bool(next()?)?;
    let transmission = parse_bool(next()?)?;
    let tires = parse_bool(next()?)?;
    let turbo_sound = next()?.parse().map_err(|_| invalid())?;
    if fields.next().is_some()
        || !(0..=2).contains(&drivetrain)
        || !(0.0..=1.0).contains(&tread_remaining)
        || !(0.0..=8.0).contains(&water_depth_mm)
        || !(0..=2).contains(&turbo_sound)
    {
        return Err(invalid());
    }
    Ok((
        key,
        VehicleSetup {
            drivetrain,
            pops,
            limiter,
            traction,
            quickshift,
            rain,
            tread_remaining,
            water_depth_mm,
            body,
            transmission,
            tires,
            turbo_sound,
        },
    ))
}

fn parse_bool(value: &str) -> io::Result<bool> {
    match value {
        "0" => Ok(false),
        "1" => Ok(true),
        _ => Err(io::Error::new(
            ErrorKind::InvalidData,
            "invalid boolean in vehicle setup",
        )),
    }
}

pub fn key(name: &str) -> String {
    name.to_ascii_lowercase()
        .chars()
        .map(|ch| if ch.is_ascii_alphanumeric() { ch } else { '_' })
        .collect()
}

pub fn load(name: &str) -> io::Result<Option<VehicleSetup>> {
    let path = config_file()?;
    let content = match fs::read_to_string(path) {
        Ok(content) => content,
        Err(error) if error.kind() == ErrorKind::NotFound => return Ok(None),
        Err(error) => return Err(error),
    };
    let wanted = key(name);
    for line in content.lines().filter(|line| !line.trim().is_empty()) {
        let (entry_key, setup) = decode(line)?;
        if entry_key == wanted {
            return Ok(Some(setup));
        }
    }
    Ok(None)
}

pub fn save(name: &str, setup: VehicleSetup) -> io::Result<()> {
    let path = config_file()?;
    let parent = path.parent().expect("config path has parent");
    fs::create_dir_all(parent)?;
    let previous = match fs::read_to_string(&path) {
        Ok(content) => content,
        Err(error) if error.kind() == ErrorKind::NotFound => String::new(),
        Err(error) => return Err(error),
    };
    let wanted = key(name);
    let mut updated = String::new();
    for line in previous.lines().filter(|line| !line.trim().is_empty()) {
        let (entry_key, _) = decode(line)?;
        if entry_key != wanted {
            updated.push_str(line);
            updated.push('\n');
        }
    }
    updated.push_str(&encode(&wanted, setup));

    let temporary = path.with_extension("setups.tmp");
    fs::write(&temporary, updated)?;
    #[cfg(windows)]
    match fs::remove_file(&path) {
        Ok(()) => {}
        Err(error) if error.kind() == ErrorKind::NotFound => {}
        Err(error) => return Err(error),
    }
    fs::rename(temporary, path)?;
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn setup_round_trips_all_vehicle_options() {
        let original = VehicleSetup {
            drivetrain: 2,
            pops: true,
            limiter: false,
            traction: true,
            quickshift: false,
            rain: true,
            tread_remaining: 0.37,
            water_depth_mm: 6.25,
            body: true,
            transmission: false,
            tires: true,
            turbo_sound: 2,
        };
        let encoded = encode("audi_r8", original);
        let (name, decoded) = decode(&encoded).unwrap();
        assert_eq!(name, "audi_r8");
        assert_eq!(decoded, original);
    }

    #[test]
    fn setup_rejects_out_of_range_values() {
        assert!(decode("car 2 1 1 1 0 1.5 3 0 0 1 1 1").is_err());
    }
}
