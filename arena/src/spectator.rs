use serde::Serialize;
use tank_ai::{Observation, Physics};

pub enum Update<'a> {
    Match(tank_ai::MatchUpdate<'a>),
    Fault { tick: u32, seat: usize, message: &'a str },
}

pub type Observer<'a> = dyn FnMut(Update<'_>) -> anyhow::Result<()> + 'a;

#[derive(Serialize)]
pub struct Tank {
    pub x: f64,
    pub y: f64,
    pub rotation: f64,
    pub size: f64,
    pub alive: bool,
}

#[derive(Serialize)]
pub struct Bullet {
    pub id: u32,
    pub x: f64,
    pub y: f64,
    pub owner: usize,
    pub bounced: bool,
}

#[derive(Serialize)]
pub struct Frame {
    pub game: u32,
    pub swapped: bool,
    pub free_for_all: bool,
    pub physics: Physics,
    pub tick: u32,
    pub width: f64,
    pub height: f64,
    pub cell: f64,
    pub wall_half_t: f64,
    pub walls: Vec<[f64; 4]>,
    pub tanks: Vec<Tank>,
    pub bullets: Vec<Bullet>,
}

impl Frame {
    pub fn melee(view: &Observation<'_>) -> Self {
        Self { free_for_all: true, ..Self::capture(1, false, view) }
    }

    pub fn capture(game: u32, swapped: bool, view: &Observation<'_>) -> Self {
        Self {
            game,
            swapped,
            free_for_all: false,
            physics: Physics::Legacy,
            tick: view.tick,
            width: view.map_width as f64 * view.scale,
            height: view.map_height as f64 * view.scale,
            cell: view.scale,
            wall_half_t: view.wall_half_t,
            walls: view.walls.to_vec(),
            tanks: view.tanks.iter().map(|tank| Tank {
                x: tank.x,
                y: tank.y,
                rotation: tank.rotation,
                size: tank.display_scale,
                alive: tank.alive,
            }).collect(),
            bullets: view.bullets.iter().map(|bullet| Bullet {
                id: bullet.id,
                x: bullet.x,
                y: bullet.y,
                owner: bullet.owner,
                bounced: bullet.has_bounced,
            }).collect(),
        }
    }
}
