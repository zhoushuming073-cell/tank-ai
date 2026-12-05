use kf_engine::{
    constants::BULLETLIFETIME,
    game::{bullet_update, Event, Game, HitRecord},
};
use crate::{arena_physics::ArenaPhysics, Physics};

// 25 Hz: round 0.15 s and 0.10 s up to whole engine steps.
const FIRE_INTERVAL: u32 = 4;
const OWNER_GRACE: i32 = 3;

pub struct Weapons {
    ready_at: Vec<u32>,
    refined: Option<ArenaPhysics>,
}

impl Weapons {
    pub fn new(seats: usize) -> Self {
        Self { ready_at: vec![0; seats], refined: None }
    }

    pub fn for_game(game: &Game, physics: Physics) -> Self {
        let mut weapons = Self::new(game.tanks_count);
        if physics.fixed_board() { weapons.refined = Some(ArenaPhysics::new(game, physics)); }
        weapons
    }

    pub fn prepare(&self, game: &mut Game, tick: u32) {
        if self.refined.is_some() { ArenaPhysics::prepare(game, tick); }
        for (tank, &ready_at) in game.tanks.iter_mut().zip(&self.ready_at) {
            tank.trigger_released = tick >= ready_at;
        }
    }

    pub fn step(&mut self, game: &mut Game, tick: u32) -> Vec<Event> {
        if let Some(physics) = &self.refined {
            physics.step(game, tick);
        } else {
            self.legacy_step(game);
        }
        for event in &game.events {
            if let Event::Fire(seat) = event {
                self.ready_at[*seat] = tick + FIRE_INTERVAL;
            }
        }
        if game.alive_count == 0 && !game.frozen {
            game.events.push(Event::RoundEnd(None));
        }
        game.events.clone()
    }

    fn legacy_step(&self, game: &mut Game) {
        // Let Killfield move all tanks and create their new shots. Advance
        // existing shots below so the match can use its own hit rules with the
        // engine's original projectile motion, wall probes and lifetime.
        let mut active = std::mem::take(&mut game.bullets);
        game.step();
        let fresh = std::mem::take(&mut game.bullets);
        let active_len = active.len();
        active.extend(fresh);
        game.bullets = active;

        if !game.frozen {
            for index in 0..active_len {
                self.advance(game, index);
            }
            game.bullets.retain(|bullet| !bullet.removed);
        }

        // This count is the actual set of live projectiles, even when a tank
        // is eliminated or a projectile expires on a crowded tile.
        for tank in &mut game.tanks {
            tank.bullets_fired = 0;
        }
        for bullet in &game.bullets {
            game.tanks[bullet.owner].bullets_fired += 1;
        }
    }

    fn advance(&self, game: &mut Game, index: usize) {
        if game.bullets[index].just_created {
            game.bullets[index].just_created = false;
            return;
        }
        // A nonzero engine collision mask leaves movement and ricochets intact.
        game.bullets[index].deadly = 1;
        bullet_update(game, index);
        let bullet = &mut game.bullets[index];
        bullet.deadly = 0;
        if bullet.removed {
            return;
        }
        let shot = *bullet;
        let armed_for_owner = shot.has_bounced && BULLETLIFETIME - shot.lifetime >= OWNER_GRACE;
        let victim = game.tanks.iter().enumerate().position(|(seat, tank)| {
            tank.alive
                && (seat != shot.owner || armed_for_owner)
                && tank.point_in_shape(shot.x, shot.y)
        });
        if let Some(victim) = victim {
            game.bullets[index].removed = true;
            game.events.push(Event::Hit { owner: shot.owner, victim });
            game.hit_records.push(HitRecord {
                bullet_id: shot.id,
                owner: shot.owner,
                victim,
                has_bounced: shot.has_bounced,
            });
            game.destroy_tank(victim);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use kf_engine::{constants::SETTLEMENT_FRAMES, duel::apply_duel_action};
    use crate::Action;

    #[test]
    fn a_held_trigger_respects_capacity_cooldown_and_lifetime() {
        let mut game = Game::range_arena(31, 10, 8);
        let mut weapons = Weapons::new(2);
        let mut fire_times = Vec::new();
        // Freeze each newly fired projectile's velocity in this fixture so the
        // limit is exercised by TTL independently of collision geometry.
        for tick in 0..=260 {
            weapons.prepare(&mut game, tick);
            apply_duel_action(&mut game, 0, Action::new(0, 0, true).0);
            let events = weapons.step(&mut game, tick);
            if events.contains(&Event::Fire(0)) {
                fire_times.push(tick);
                let shot = game.bullets.last_mut().unwrap();
                shot.x_speed = 0.0;
                shot.y_speed = 0.0;
            }
            assert!(game.bullets.len() <= 5);
        }
        assert_eq!(&fire_times[..6], &[0, 4, 8, 12, 16, 251]);
    }

    #[test]
    fn a_young_ricochet_protects_its_owner_then_can_force_a_draw() {
        let mut game = Game::range_arena(31, 10, 8);
        let mut weapons = Weapons::new(2);
        game.destroy_tank(1);
        let tank = game.tanks[0];
        game.inject_bullet(0, tank.x, tank.y, tank.rotation);
        let bullet = game.bullets.last_mut().unwrap();
        bullet.x = tank.x;
        bullet.y = tank.y;
        bullet.x_speed = 0.0;
        bullet.y_speed = 0.0;
        bullet.has_bounced = true;
        bullet.just_created = false;
        for tick in 0..2 {
            let events = weapons.step(&mut game, tick);
            assert!(game.tanks[0].alive);
            assert!(!events.contains(&Event::RoundEnd(None)));
        }
        let events = weapons.step(&mut game, 2);
        assert!(events.contains(&Event::RoundEnd(None)));
        assert!(game.bullets.is_empty());

        let mut game = Game::range_arena(31, 10, 8);
        let mut weapons = Weapons::new(2);
        game.destroy_tank(1);
        for tick in 0..SETTLEMENT_FRAMES as u32 - 1 {
            assert!(!weapons.step(&mut game, tick).contains(&Event::RoundEnd(Some(0))));
        }
        assert!(weapons.step(&mut game, SETTLEMENT_FRAMES as u32 - 1).contains(&Event::RoundEnd(Some(0))));
    }

    #[test]
    fn a_dead_opponents_projectile_can_still_eliminate_the_survivor() {
        let mut game = Game::range_arena(31, 10, 8);
        let mut weapons = Weapons::new(2);
        let target = game.tanks[0];
        game.inject_bullet(1, target.x, target.y, target.rotation);
        let bullet = game.bullets.last_mut().unwrap();
        bullet.x = target.x;
        bullet.y = target.y;
        bullet.x_speed = 0.0;
        bullet.y_speed = 0.0;
        bullet.just_created = false;
        game.destroy_tank(1);

        let events = weapons.step(&mut game, 0);
        assert!(events.contains(&Event::Hit { owner: 1, victim: 0 }));
        assert!(events.contains(&Event::RoundEnd(None)));
        assert!(game.bullets.is_empty());
        assert_eq!(game.tanks[1].bullets_fired, 0);
    }

}
