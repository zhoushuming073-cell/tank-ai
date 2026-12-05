use std::io::{self, BufRead, Read, Write};

use serde::{Deserialize, Serialize};
use tank_ai::{BulletView, Observation, TankView};

pub const VERSION: u32 = 1;
pub const FULL_FIELD_VERSION: u32 = 2;
pub const TICK_HZ: u32 = 25;
pub const MAX_OBSERVE_BYTES: usize = 256 * 1024;
pub const MAX_REPLY_BYTES: usize = 4 * 1024;

#[derive(Debug, Serialize)]
#[serde(tag = "type", rename_all = "snake_case")]
pub enum Request<'a> {
    Init {
        protocol_version: u32,
        seat: usize,
        tick_hz: u32,
    },
    Observe {
        tick: u32,
        observation: &'a Observation<'a>,
    },
    Stop,
}

#[derive(Debug, Deserialize)]
#[serde(tag = "type", rename_all = "snake_case")]
pub enum Incoming {
    Init {
        protocol_version: u32,
        seat: usize,
        tick_hz: u32,
    },
    Observe {
        tick: u32,
        observation: OwnedObservation,
    },
    Stop,
}

#[derive(Debug, Serialize, Deserialize)]
#[serde(tag = "type", rename_all = "snake_case", deny_unknown_fields)]
pub enum Reply {
    Ready {
        protocol_version: u32,
    },
    Action {
        tick: u32,
        throttle: i8,
        turn: i8,
        fire: bool,
    },
}

#[derive(Debug, Deserialize)]
pub struct OwnedObservation {
    pub tick: u32,
    pub seat: usize,
    map_width: usize,
    map_height: usize,
    scale: f64,
    wall_half_t: f64,
    walls: Vec<[f64; 4]>,
    tanks: Vec<TankView>,
    bullets: Vec<BulletView>,
    max_bullets: i32,
}

impl OwnedObservation {
    pub fn borrow(&self) -> Observation<'_> {
        Observation {
            tick: self.tick,
            seat: self.seat,
            map_width: self.map_width,
            map_height: self.map_height,
            scale: self.scale,
            wall_half_t: self.wall_half_t,
            walls: &self.walls,
            tanks: &self.tanks,
            bullets: &self.bullets,
            max_bullets: self.max_bullets,
        }
    }
}

pub fn read_line(reader: &mut impl BufRead, limit: usize) -> io::Result<Option<Vec<u8>>> {
    let mut bytes = Vec::new();
    let n = Read::take(reader, (limit + 1) as u64).read_until(b'\n', &mut bytes)?;
    if n == 0 {
        return Ok(None);
    }
    if n > limit || bytes.last() != Some(&b'\n') {
        return Err(io::Error::new(
            io::ErrorKind::InvalidData,
            "oversized or unterminated JSON line",
        ));
    }
    Ok(Some(bytes))
}

pub fn write_reply(writer: &mut impl Write, reply: &Reply) -> anyhow::Result<()> {
    serde_json::to_writer(&mut *writer, reply)?;
    writer.write_all(b"\n")?;
    writer.flush()?;
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn bounded_lines_require_a_terminator() {
        let mut input = &b"first\nsecond\n"[..];
        assert_eq!(read_line(&mut input, 6).unwrap(), Some(b"first\n".to_vec()));
        assert!(read_line(&mut input, 6).is_err());
        assert!(read_line(&mut &b"missing newline"[..], 64).is_err());
        assert_eq!(read_line(&mut &b""[..], 64).unwrap(), None);
    }

    #[test]
    fn action_schema_requires_types_and_exact_fields() {
        assert!(serde_json::from_str::<Reply>(
            r#"{"type":"action","tick":0,"throttle":-1,"turn":1,"fire":false}"#
        )
        .is_ok());
        for line in [
            r#"{"type":"action","tick":0,"throttle":0,"turn":0,"fire":0}"#,
            r#"{"type":"action","tick":0,"throttle":0,"turn":0,"fire":true,"extra":null}"#,
            r#"{"type":"action","tick":0,"tick":1,"throttle":0,"turn":0,"fire":true}"#,
        ] {
            assert!(serde_json::from_str::<Reply>(line).is_err());
        }
    }
}
