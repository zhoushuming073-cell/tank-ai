//! GPT-6.2 entry: deterministic ricochet-aware receding-horizon controller.
//! All inputs come from the public Observation. The engine is never mutated.
use crate::{Action, Bot, Observation, TankView};
use kf_engine::{constants as c, maze::WallGrid, game::{Game, tank_update}};
use std::sync::Arc;
use std::collections::VecDeque;

const H: usize = 24;
const BLOCKS: [usize;7] = [1,3,4,4,4,4,4];
const MAX_WIDTH: usize = 16;
const MAX_SEATS: usize = 10;
const BULLET_RADIUS: f64 = 3.5;
const MUZZLE: f64 = 24.0;
const OWNER_GRACE: i32 = 3;
const TAIL: usize = 8;
const SAFE_H: usize = H + TAIL;
const MODE_COUNT: usize = 9;
const AIM_MAX_DELAY: usize = 18;
const SHOT_H: usize = 100;
const MOVES: [(i8,i8);9] = [
    (0,0),(1,0),(1,-1),(1,1),(0,-1),(0,1),(-1,0),(-1,-1),(-1,1)
];

#[derive(Clone, Copy, Debug, Default)]
struct V { x:f64, y:f64 }
impl V {
    fn new(x:f64,y:f64)->Self { Self{x,y} }
    fn add(self,b:Self)->Self { Self::new(self.x+b.x,self.y+b.y) }
    fn sub(self,b:Self)->Self { Self::new(self.x-b.x,self.y-b.y) }
    fn mul(self,k:f64)->Self { Self::new(self.x*k,self.y*k) }
    fn norm(self)->f64 { self.x.hypot(self.y) }
    fn dist2(self,b:Self)->f64 { let d=self.sub(b);d.x*d.x+d.y*d.y }
    fn dist(self,b:Self)->f64 { self.sub(b).norm() }
}
fn heading(a:f64)->V { let r=(a-90.0).to_radians(); V::new(r.cos(),r.sin()) }
fn angle(v:V)->f64 { v.y.atan2(v.x).to_degrees()+90.0 }
fn delta(a:f64,b:f64)->f64 { (a-b+180.0).rem_euclid(360.0)-180.0 }

#[derive(Clone,Copy,Debug,Default)]
struct Pose { p:V, a:f64 }
fn pose(t:&TankView)->Pose { Pose{p:V::new(t.x,t.y),a:t.rotation} }
fn wall(g:&WallGrid,p:V)->bool { g.hit(p.x,p.y) }
/// Private forward model constructed solely from public observations.
/// Only the public wall geometry and observed tank attributes are used.
/// The fixed local seed is unrelated to the match seed. No local Game::step.
fn advance(scratch:&mut Game,p:Pose,t:&TankView,m:(i8,i8))->Pose {
    let q=&mut scratch.tanks[0];
    q.x=p.p.x;q.y=p.p.y;q.rotation=p.a;q.alive=true;
    q.forward_speed=t.forward_speed;q.backup_speed=t.backup_speed;
    q.turn_speed=t.turn_speed;q.display_scale=t.display_scale;
    q.forward=m.0>0;q.backup=m.0<0;q.turn_left=m.1<0;q.turn_right=m.1>0;
    q.forward_amount=None;q.backup_amount=None;
    q.turn_left_amount=None;q.turn_right_amount=None;
    q.fire=false;
    tank_update(scratch,0);
    let q=&scratch.tanks[0];
    Pose{p:V::new(q.x,q.y),a:q.rotation}
}

/// Signed distance to the actual base + barrel union (negative means inside).
fn rect_dist(x:f64,y:f64,hx:f64,hy:f64)->f64 {
    let a=x.abs()-hx; let b=y.abs()-hy;
    a.max(0.0).hypot(b.max(0.0))+a.max(b).min(0.0)
}
fn shape_dist(p:Pose,s:f64,point:V)->f64 {
    let d=point.sub(p.p);
    let (sn,co)=p.a.to_radians().sin_cos();
    let x=d.x*co+d.y*sn; let y=-d.x*sn+d.y*co;
    rect_dist(x,y,30.5*s,40.5*s).min(rect_dist(x,y+27.5*s,8.5*s,27.5*s))
}

#[derive(Clone,Copy,Debug)]
struct Ray { p:V, v:V, bounced:bool }
impl Ray {
    fn step(&mut self,g:&WallGrid) {
        for _ in 0..c::BULLETHITCHECKINTERVALS {
            let old=self.p; self.p=old.add(self.v);
            if wall(g,self.p) {
                self.bounced=true;
                let xi=wall(g,V::new(old.x-self.v.x,old.y+self.v.y));
                let yi=wall(g,V::new(old.x+self.v.x,old.y-self.v.y));
                if xi && !yi { self.v.y= -self.v.y; }
                else if yi && !xi { self.v.x= -self.v.x; }
                else { self.v=self.v.mul(-1.0); }
                self.p=old.add(self.v);
            }
        }
    }
    /// Arena Compatible physics: muzzle is 24 px ahead and bullet speed is
    /// twice the firing tank's forward speed (12.8 px/tick at 6.4 px/tick).
    /// BulletView velocity is expressed per collision substep.
    fn shot(p:Pose,forward_speed:f64)->Self {
        let h=heading(p.a);
        Self {
            p:p.p.add(h.mul(MUZZLE)),
            v:h.mul(forward_speed*2.0/c::BULLETHITCHECKINTERVALS as f64),
            bounced:false,
        }
    }
}

#[derive(Clone,Copy)]
struct Threat { p:V, weight:f64 }
type Forecast = Vec<Vec<Threat>>;
#[derive(Clone)]
struct EnemyPrediction {
    seat: usize,
    tank: TankView,
    paths: Vec<Vec<Pose>>,
    modes: [f64; MODE_COUNT],
}

fn next_fire_tick(o:&Observation<'_>, enemy:&TankView, seat:usize)->Option<usize> {
    let cooldown = if enemy.trigger_released { 1 } else { 2 };
    if enemy.bullets_fired < o.max_bullets {
        return Some(cooldown);
    }
    // A full rack can become available during the forecast if an existing
    // projectile expires. Hits may free a slot earlier, so this is conservative.
    let soonest = o.bullets.iter()
        .filter(|b| b.owner == seat && b.lifetime > 0)
        .map(|b| b.lifetime as usize)
        .min()?;
    let tick = cooldown.max(soonest.saturating_add(1));
    (tick <= SAFE_H).then_some(tick)
}

fn owner_can_be_hit(has_bounced:bool,age:i32)->bool {
    has_bounced && age>=OWNER_GRACE
}

/// Known rounds are hard hazards. Speculative rounds are distributed across
/// every live opponent, with total uncertainty weight capped as player count grows.
fn threats(g:&WallGrid,o:&Observation<'_>,enemies:&[EnemyPrediction])->Forecast {
    let mut f=vec![Vec::new();SAFE_H+1];

    for b in o.bullets {
        if b.lifetime <= 0 { continue; }
        let age = c::BULLETLIFETIME - b.lifetime;
        let own_round = b.owner == o.seat;
        let mut r=Ray {
            p:V::new(b.x,b.y),
            v:V::new(b.x_speed,b.y_speed),
            bounced:b.has_bounced,
        };
        for i in 1..=SAFE_H.min(b.lifetime as usize) {
            r.step(g);
            // A currently harmless own round can ricochet during this forecast.
            // It becomes dangerous only once both conditions are satisfied.
            if !own_round || owner_can_be_hit(r.bounced,age+i as i32) {
                f[i].push(Threat{p:r.p,weight:1.0});
            }
        }
    }

    let shooters:Vec<&EnemyPrediction> = enemies.iter()
        .filter(|e| next_fire_tick(o,&e.tank,e.seat).is_some())
        .collect();
    let count=shooters.len();
    if count>0 {
        let total_weight=(0.30*(count as f64).sqrt()).min(0.90);
        let per_shooter=total_weight/count as f64;
        for e in shooters {
            let fire_tick=next_fire_tick(o,&e.tank,e.seat).unwrap_or(1);
            for (mode,path) in e.paths.iter().enumerate() {
                if path.is_empty() { continue; }
                let q=path[fire_tick.min(path.len()-1)];
                let muzzle=q.p.add(heading(q.a).mul(MUZZLE));
                if !clear(g,q.p,muzzle,o.scale) { continue; }
                let mut r=Ray::shot(q,e.tank.forward_speed);
                let weight=per_shooter*(0.65*e.modes[mode]+0.35/MODE_COUNT as f64);
                for i in fire_tick+1..=SAFE_H {
                    r.step(g);
                    f[i].push(Threat{p:r.p,weight});
                }
            }
        }
    }
    f
}

fn danger(p:Pose,s:f64,scale:f64,ts:&[Threat])->f64 {
    let mut cost=0.0;
    for t in ts {
        if p.p.dist2(t.p)>(0.65*scale).powi(2) {continue;}
        let d=(shape_dist(p,s,t.p)-BULLET_RADIUS)/scale;
        if d<=0.0 {cost+=t.weight*(250.0-60.0*d);}
        else if d<0.18 {cost+=t.weight*9.0*(1.0-d/0.18).powi(2);}
    }
    cost
}

/// Graph over cell centers; a shared immutable map is not privileged state.
struct Nav { w:usize,h:usize,s:f64,dist:Vec<u16>,links:Vec<Vec<usize>> }
impl Nav {
    fn idx(&self,p:V)->usize {
        let x=(p.x/self.s).floor().clamp(0.0,(self.w-1) as f64) as usize;
        let y=(p.y/self.s).floor().clamp(0.0,(self.h-1) as f64) as usize;
        y*self.w+x
    }
    fn center(&self,i:usize)->V { V::new((i%self.w) as f64*self.s+self.s/2.0,(i/self.w) as f64*self.s+self.s/2.0) }
    fn new(g:&WallGrid,o:&Observation<'_>,target:V)->Self {
        let mut n=Self{w:o.map_width.max(1),h:o.map_height.max(1),s:o.scale,dist:Vec::new(),links:Vec::new()};
        let size=n.w*n.h;
        n.links=vec![vec![];size]; n.dist=vec![u16::MAX;size];
        for i in 0..size {
            let x=i%n.w;let y=i/n.w;
            for (dx,dy) in [(1isize,0isize),(-1,0),(0,1),(0,-1)] {
                let xx=x as isize+dx;let yy=y as isize+dy;
                if xx<0||yy<0||xx>=n.w as isize||yy>=n.h as isize {continue;}
                let j=yy as usize*n.w+xx as usize;
                if !wall(g,n.center(i).add(n.center(j)).mul(0.5)) {n.links[i].push(j);}
            }
        }
        let root=n.idx(target);n.dist[root]=0;
        let mut q=VecDeque::new();q.push_back(root);
        while let Some(i)=q.pop_front() {
            for &j in &n.links[i] {
                if n.dist[j]==u16::MAX {n.dist[j]=n.dist[i]+1;q.push_back(j);}
            }
        }
        n
    }
    fn waypoint(&self,p:V,target:V)->(V,f64) {
        let i=self.idx(p);
        let d=self.dist[i];
        if d==0 || d==u16::MAX {return (target,p.dist(target)/self.s);}
        let mut best=self.center(i); let mut value=f64::INFINITY;
        for &j in &self.links[i] {
            if self.dist[j]<d {
                let w=self.center(j);
                let v=p.dist(w)/self.s+self.dist[j] as f64;
                if v<value {value=v;best=w;}
            }
        }
        if !value.is_finite(){(target,p.dist(target)/self.s)}else{(best,value)}
    }
}
fn clear(g:&WallGrid,a:V,b:V,scale:f64)->bool {
    let d=b.sub(a);let steps=(d.norm()/(scale*0.04)).ceil().max(1.0) as usize;
    (1..steps).all(|i| !wall(g,a.add(d.mul(i as f64/steps as f64))))
}

/// Online EM for the latent uniform-refresh event in the action HMM.
/// The refresh event can also select the same action; it is not the
/// probability of a visibly different action.
fn posterior(prior:[f64;MODE_COUNT],like:[f64;MODE_COUNT],refresh:&mut f64)->[f64;MODE_COUNT] {
    let q=*refresh;
    let mut post=[0.0;MODE_COUNT];
    let mut z=0.0;
    for i in 0..MODE_COUNT {
        post[i]=((1.0-q)*prior[i]+q/MODE_COUNT as f64)*like[i];
        z+=post[i];
    }
    if z<=1e-15 {return [1.0/MODE_COUNT as f64;MODE_COUNT];}
    let uniform_evidence=like.iter().sum::<f64>()/MODE_COUNT as f64;
    let event=(q*uniform_evidence/z).clamp(0.0,1.0);
    *refresh=(0.96*q+0.04*event).clamp(0.03,0.75);
    for p in &mut post {*p/=z;}
    post
}
fn update_modes(scratch:&mut Game,prev:Pose,current:Pose,t:&TankView,scale:f64,
                prior:[f64;MODE_COUNT],refresh:&mut f64)->[f64;MODE_COUNT] {
    let mut like=[0.0;MODE_COUNT];
    for (i,&m) in MOVES.iter().enumerate() {
        let q=advance(scratch,prev,t,m);
        let dp=q.p.dist(current.p)/(0.035*scale).max(0.01);
        let da=delta(q.a,current.a)/4.0;
        like[i]=(-0.5*(dp*dp+da*da).min(60.0)).exp();
    }
    posterior(prior,like,refresh)
}

/// Predict all nine legal movement modes for a configurable horizon.
/// After eight ticks a sustained turn is straightened to avoid implausible
/// long-horizon rotation while preserving the near-term action hypothesis.
fn enemy_paths(scratch:&mut Game,t:&TankView,horizon:usize)->Vec<Vec<Pose>> {
    let mut paths=Vec::with_capacity(MODE_COUNT);
    for &m in &MOVES {
        let mut p=pose(t);
        let mut path=vec![p];
        for k in 1..=horizon {
            let u=if k<=8 {m}else{(m.0,0)};
            let old=p;
            p=advance(scratch,p,t,u);
            path.push(p);
            if k>8 && p.p.dist2(old.p)==0.0 && delta(p.a,old.a)==0.0 {
                path.resize(horizon+1,p);
                break;
            }
        }
        paths.push(path);
    }
    paths
}

/// Discounted first-hit objective over a mixed posterior and broad scenario prior.
/// A projectile is consumed on a hit, so later contacts in that scenario do not count.
/// Known self-hits during the planned movement prefix disqualify the shot.
/// Discounted first-hit objective over a mixed posterior and broad scenario prior.
/// Arena shots start 24 px ahead of the hull and travel at 2x the shooter's forward speed.
/// Owner damage is possible only after a ricochet and three elapsed ticks.
fn shot_value(g:&WallGrid,p:Pose,scale:f64,enemy:&TankView,paths:&[Vec<Pose>],
              weights:&[f64;MODE_COUNT],own:&[Pose],own_scale:f64,
              shooter_speed:f64,limit:usize,delay:usize)->f64 {
    let muzzle=p.p.add(heading(p.a).mul(MUZZLE));
    if !clear(g,p.p,muzzle,scale) { return -1.0; }

    let mut ray=Ray::shot(p,shooter_speed);
    let mut values=[0.0f64;MODE_COUNT];
    let mut hit=[false;MODE_COUNT];
    let mut self_risk=0.0f64;
    for i in 1..=limit.min(SHOT_H) {
        ray.step(g);
        let discount=1.0/(1.0+0.032*i as f64);

        if ray.bounced && i>=OWNER_GRACE as usize && i+1<own.len() {
            let q=own[i+1];
            if ray.p.dist2(q.p)<(scale*0.65).powi(2) {
                let d=(shape_dist(q,own_scale,ray.p)-BULLET_RADIUS)/scale;
                if d<=0.0 { return -3.0; }
                if d<0.065 { self_risk=self_risk.max(0.50*(1.0-d/0.065)); }
            }
        }

        for (j,path) in paths.iter().enumerate() {
            if hit[j] || path.is_empty() { continue; }
            // The target moves on the firing tick before the projectile advances.
            let ep=path[(i+1+delay).min(path.len()-1)];
            if ray.p.dist2(ep.p)>(scale*0.65).powi(2) { continue; }
            let d=(shape_dist(ep,enemy.display_scale,ray.p)-BULLET_RADIUS)/scale;
            if d<=0.0 { values[j]=discount;hit[j]=true; }
            else if d<0.12 { values[j]=values[j].max(0.18*discount*(1.0-d/0.12)); }
        }
        if hit.iter().all(|&v|v) { break; }
    }
    let score:f64=values.iter().zip(weights)
        .map(|(v,w)|v*(0.65*w+0.35/MODE_COUNT as f64)).sum();
    score-self_risk
}

#[derive(Clone)]
struct Node {
    p:Pose, cost:f64, rank:f64, first:usize, path:[Pose;SAFE_H+1],
    controls:[usize;SAFE_H], len:usize, last:usize, hit_at:usize,
}
impl Node {
    fn root(p:Pose,last:usize)->Self {
        Self{p,cost:0.0,rank:0.0,first:0,path:[p;SAFE_H+1],
             controls:[last;SAFE_H],len:0,last,hit_at:SAFE_H+1}
    }
    fn push(&mut self,p:Pose,idx:usize) {
        self.p=p;self.controls[self.len]=idx;self.len+=1;self.path[self.len]=p;
    }
}
fn known_hit(p:Pose,s:f64,scale:f64,ts:&[Threat])->bool {
    ts.iter().any(|t|t.weight>=1.0 && p.p.dist2(t.p)<(0.65*scale).powi(2) && shape_dist(p,s,t.p)<=BULLET_RADIUS)
}
fn node_cmp(a:&Node,b:&Node)->std::cmp::Ordering {
    b.hit_at.cmp(&a.hit_at).then_with(||a.rank.total_cmp(&b.rank))
}
fn tactical(g:&WallGrid,n:&Nav,p:Pose,e:Pose,scale:f64,
              aim:Option<(f64,f64)>,live:bool,endgame:bool)->f64 {
    if !live { return 0.0; }
    let (way,d)=n.waypoint(p.p,e.p);
    let direct=clear(g,p.p,e.p,scale);
    let range=p.p.dist(e.p)/scale;
    let desired=if endgame {0.80}else{1.30};
    let distance_cost=if direct {
        (range-desired).abs()*if range<0.5 {4.0}else{1.35}
    } else {
        d*1.45
    };
    let target_angle=angle(way.sub(p.p));
    let nav_heading=delta(p.a,target_angle).abs()/180.0;
    let mut orient=nav_heading.min(0.30+(1.0-nav_heading)*0.6)*0.55;
    if let Some((a,q))=aim {
        orient+=delta(p.a,a).abs()/180.0*q*1.9;
    }
    distance_cost+orient
}

/// Select a reachable, shootable opponent rather than assuming tanks[1-seat].
/// Route length dominates; line of sight, firing alignment and local crowding
/// break ties. A small hysteresis prevents target oscillation.
fn target_score(walls:&WallGrid,bullets:&WallGrid,o:&Observation<'_>,
                me:&TankView,seat:usize)->f64 {
    let enemy=&o.tanks[seat];
    let p=pose(me);
    let e=pose(enemy);
    let nav=Nav::new(walls,o,e.p);
    let cells=nav.dist[nav.idx(p.p)];
    let route=if cells==u16::MAX {
        p.p.dist(e.p)/o.scale+8.0
    } else {
        cells as f64
    };
    let range=p.p.dist(e.p)/o.scale;
    let turn=delta(p.a,angle(e.p.sub(p.p))).abs()/180.0;
    let bearing_to_me=angle(p.p.sub(e.p));
    let aimed_at_me=(1.0-delta(e.a,bearing_to_me).abs()/180.0).clamp(0.0,1.0);
    let crowd=o.tanks.iter().enumerate()
        .filter(|(i,t)| *i!=seat && *i!=o.seat && t.alive
            && V::new(t.x,t.y).dist(e.p)<1.25*o.scale)
        .count() as f64;
    let los=if clear(bullets,p.p,e.p,o.scale) {1.0}else{0.0};
    route+0.20*range+0.35*turn+0.12*crowd-0.25*aimed_at_me-0.20*los
}

fn choose_target(walls:&WallGrid,bullets:&WallGrid,o:&Observation<'_>,
                 me:&TankView,previous:Option<usize>)->Option<usize> {
    let mut best:Option<(usize,f64)>=None;
    for seat in 0..o.tanks.len() {
        if seat==o.seat || !o.tanks[seat].alive { continue; }
        let score=target_score(walls,bullets,o,me,seat);
        if best.map_or(true,|(_,v)|score<v) { best=Some((seat,score)); }
    }
    let (best_seat,best_score)=best?;
    if let Some(old)=previous.filter(|&s|s<o.tanks.len() && s!=o.seat && o.tanks[s].alive) {
        let old_score=target_score(walls,bullets,o,me,old);
        if old_score<=best_score+0.55 { return Some(old); }
    }
    Some(best_seat)
}

/// Softly discourage entering another tank's predicted hull envelope.
/// Each opponent contributes its HMM-weighted nine-mode position forecast.
fn tank_danger(p:Pose,scale:f64,tick:usize,enemies:&[EnemyPrediction])->f64 {
    let contact=0.58*scale;
    let mut cost=0.0;
    for e in enemies {
        for (mode,path) in e.paths.iter().enumerate() {
            if path.is_empty() { continue; }
            let q=path[tick.min(path.len()-1)];
            let d=p.p.dist(q.p);
            if d<contact {
                let z=1.0-d/contact;
                cost+=e.modes[mode]*10.0*z*z;
            }
        }
    }
    cost
}

#[derive(Clone,Copy)]
struct EnemyTrack {
    previous: Option<Pose>,
    modes: [f64;MODE_COUNT],
    refresh: f64,
}
impl Default for EnemyTrack {
    fn default()->Self {
        Self {
            previous:None,
            modes:[1.0/MODE_COUNT as f64;MODE_COUNT],
            refresh:0.20,
        }
    }
}

pub struct Gpt62 {
    scratch:Option<Game>,
    tracks:[EnemyTrack;MAX_SEATS],
    aim:Option<(f64,f64)>,
    last_move:usize,
    previous_plan:Option<[usize;SAFE_H]>,
    target:Option<usize>,
}
impl Default for Gpt62 {
    fn default()->Self {
        Self {
            scratch:None,
            tracks:[EnemyTrack::default();MAX_SEATS],
            aim:None,
            last_move:0,
            previous_plan:None,
            target:None,
        }
    }
}
impl Gpt62 { pub fn new()->Self {Self::default()} }

impl Bot for Gpt62 {
    fn decide(&mut self,o:&Observation<'_>)->Action {
        if !(2..=MAX_SEATS).contains(&o.tanks.len()) || o.seat>=o.tanks.len() || o.scale<=0.0 {
            return Action::IDLE;
        }
        let me=&o.tanks[o.seat];
        if !me.alive { return Action::IDLE; }

        if self.scratch.is_none() || o.tick==0 {
            let mut local=Game::new(0x4d5043,2);
            local.wall_grid=Arc::new(WallGrid::new(o.walls,o.wall_half_t,o.scale));
            local.scale=o.scale;
            local.frozen=false;
            self.scratch=Some(local);
            self.tracks=[EnemyTrack::default();MAX_SEATS];
            self.aim=None;
            self.last_move=0;
            self.previous_plan=None;
            self.target=None;
        }

        let scratch=self.scratch.as_mut().unwrap();
        let grid=scratch.wall_grid.clone();
        let walls=grid.as_ref();
        // Arena bullet sweeps inflate each wall by the 3.5 px projectile radius.
        let bullet_grid=WallGrid::new(o.walls,o.wall_half_t+BULLET_RADIUS,o.scale);
        let p=pose(me);

        for seat in 0..o.tanks.len() {
            if seat==o.seat { continue; }
            let enemy=&o.tanks[seat];
            let track=&mut self.tracks[seat];
            if !enemy.alive {
                *track=EnemyTrack::default();
                continue;
            }
            let current=pose(enemy);
            if let Some(previous)=track.previous {
                track.modes=update_modes(
                    scratch,previous,current,enemy,o.scale,track.modes,&mut track.refresh
                );
            }
            track.previous=Some(current);
        }

        let active_count=o.tanks.iter().filter(|t|t.alive).count();
        let target=choose_target(walls,&bullet_grid,o,me,self.target);
        if target!=self.target {
            self.aim=None;
            self.previous_plan=None;
            self.last_move=0;
        }
        self.target=target;

        let mut enemies=Vec::with_capacity(active_count.saturating_sub(1));
        for seat in 0..o.tanks.len() {
            if seat==o.seat || !o.tanks[seat].alive { continue; }
            let enemy=o.tanks[seat];
            let horizon=if Some(seat)==target {SHOT_H+1+AIM_MAX_DELAY}else{SAFE_H};
            let paths=enemy_paths(scratch,&enemy,horizon);
            enemies.push(EnemyPrediction {
                seat,
                tank:enemy,
                paths,
                modes:self.tracks[seat].modes,
            });
        }

        let target_prediction=target.and_then(|seat|enemies.iter().find(|e|e.seat==seat));
        let target_pose=target_prediction.map_or(p,|e|pose(&e.tank));
        let nav=Nav::new(walls,o,target_pose.p);
        let forecast=threats(&bullet_grid,o,&enemies);
        let endgame=active_count<=2;

        if target_prediction.is_none() {
            // Last-tank settlement: continue planning against residual rounds
            // even after every opponent has been eliminated.
            self.aim=None;
        } else if o.tick%5==0 {
            let target_enemy=target_prediction.unwrap();
            let mut best=(p.a,0.0f64);
            for direction in [-1i8,1] {
                let mut q=p;
                for delay in 0..=AIM_MAX_DELAY {
                    if delay>0 { q=advance(scratch,q,me,(0,direction)); }
                    if direction==1 && delay==0 { continue; }
                    let value=shot_value(
                        &bullet_grid,q,o.scale,&target_enemy.tank,&target_enemy.paths,
                        &target_enemy.modes,&[q;H+1],me.display_scale,me.forward_speed,
                        SHOT_H,delay
                    )/(1.0+0.045*delay as f64);
                    if value>best.1 { best=(q.a,value); }
                }
            }
            self.aim=if best.1>0.10 {Some(best)}else{None};
        }

        // The 100 ms match budget is shared with serialization and process I/O.
        // Shrink the beam as the arena gets crowded or the projectile field grows.
        let beam_width=if active_count>=8 || o.bullets.len()>48 {
            8
        } else if active_count>=5 || o.bullets.len()>24 {
            12
        } else {
            MAX_WIDTH
        };

        let mut beam=vec![Node::root(p,self.last_move)];
        let mut elapsed=0;
        for (depth,&block) in BLOCKS.iter().enumerate() {
            let mut next=Vec::with_capacity(beam.len()*MOVES.len());
            for node in &beam {
                for (idx,&mv) in MOVES.iter().enumerate() {
                    let mut n=node.clone();
                    if depth==0 { n.first=idx; }
                    n.cost+=if idx==n.last {0.0}else{0.025};
                    n.last=idx;
                    let mut tc=0.0;
                    for k in 1..=block {
                        let old=n.p;
                        let q=advance(scratch,n.p,me,mv);
                        n.push(q,idx);
                        let t=elapsed+k;
                        if known_hit(n.p,me.display_scale,o.scale,&forecast[t]) {
                            n.hit_at=n.hit_at.min(t);
                        }
                        let risk=danger(n.p,me.display_scale,o.scale,&forecast[t]);
                        let crowd=tank_danger(n.p,o.scale,t,&enemies);
                        n.cost+=risk*(1.0-0.025*t as f64)+crowd*(1.0-0.015*t as f64);
                        if mv.0!=0 && n.p.p.dist(old.p)<me.backup_speed*0.15 {
                            n.cost+=0.06;
                        }
                        if k==block {
                            tc=tactical(
                                &bullet_grid,&nav,n.p,target_pose,o.scale,self.aim,
                                target_prediction.is_some(),endgame
                            );
                            n.cost+=0.035*block as f64*tc;
                        }
                    }
                    n.rank=n.cost+tc;
                    next.push(n);
                }
            }
            next.sort_by(node_cmp);
            elapsed+=block;
            let mut kept:Vec<Node>=Vec::with_capacity(beam_width);
            for n in next {
                if kept.iter().any(|k|k.first==n.first
                    && k.p.p.dist(n.p.p)<o.scale*0.07
                    && delta(k.p.a,n.p.a).abs()<8.0) {
                    continue;
                }
                kept.push(n);
                if kept.len()>=beam_width { break; }
            }
            if kept.is_empty() { break; }
            beam=kept;
        }

        // Re-evaluate the shifted winning plan under the new observation.
        // It is an extra candidate, but cannot bypass projectile/tank risk ordering.
        if let Some(previous)=self.previous_plan {
            let mut n=Node::root(p,self.last_move);
            n.first=previous[1];
            let mut tick=0;
            for &block in &BLOCKS {
                for _ in 0..block {
                    let idx=previous[tick+1];
                    let mv=MOVES[idx];
                    if idx!=n.last { n.cost+=0.025; }
                    n.last=idx;
                    let old=n.p;
                    let q=advance(scratch,n.p,me,mv);
                    n.push(q,idx);
                    tick+=1;
                    if known_hit(n.p,me.display_scale,o.scale,&forecast[tick]) {
                        n.hit_at=n.hit_at.min(tick);
                    }
                    n.cost+=danger(n.p,me.display_scale,o.scale,&forecast[tick])
                        *(1.0-0.025*tick as f64)
                        +tank_danger(n.p,o.scale,tick,&enemies)*(1.0-0.015*tick as f64);
                    if mv.0!=0 && n.p.p.dist(old.p)<me.backup_speed*0.15 {
                        n.cost+=0.06;
                    }
                }
                let tc=tactical(
                    &bullet_grid,&nav,n.p,target_pose,o.scale,self.aim,
                    target_prediction.is_some(),endgame
                );
                n.cost+=0.035*block as f64*tc;
                n.rank=n.cost+tc;
            }
            beam.push(n);
            beam.sort_by(node_cmp);
        }

        // Extend the horizon when a known projectile remains beyond the MPC window.
        if forecast[H+1..].iter().any(|ts|ts.iter().any(|t|t.weight>=1.0)) {
            for node in &mut beam {
                let mut best:Option<Node>=None;
                for (idx,&mv) in MOVES.iter().enumerate() {
                    let mut n=node.clone();
                    for t in H+1..=SAFE_H {
                        let q=advance(scratch,n.p,me,mv);
                        n.push(q,idx);
                        if known_hit(n.p,me.display_scale,o.scale,&forecast[t]) {
                            n.hit_at=n.hit_at.min(t);
                        }
                        n.cost+=0.35*danger(n.p,me.display_scale,o.scale,&forecast[t])
                            +0.35*tank_danger(n.p,o.scale,t,&enemies);
                    }
                    n.rank=node.rank+(n.cost-node.cost);
                    if best.as_ref().map_or(true,|b|node_cmp(&n,b).is_lt()) {
                        best=Some(n);
                    }
                }
                if let Some(n)=best { *node=n; }
            }
            beam.sort_by(node_cmp);
        }

        let mut selected=0usize;
        let mut fire=false;
        let mut objective=beam[0].rank;
        if let Some(target_enemy)=target_prediction {
            if me.trigger_released && me.bullets_fired<o.max_bullets {
                let ammo_pressure=me.bullets_fired>=o.max_bullets.saturating_sub(2).max(1);
                let threshold=if endgame {0.12}else if ammo_pressure {0.24}else{0.16};
                for (i,n) in beam.iter().enumerate() {
                    if n.hit_at<beam[0].hit_at || n.rank>beam[0].rank+2.0 { continue; }
                    let value=shot_value(
                        &bullet_grid,n.path[1],o.scale,&target_enemy.tank,&target_enemy.paths,
                        &target_enemy.modes,&n.path[..=n.len],me.display_scale,me.forward_speed,
                        SHOT_H,0
                    );
                    if value>threshold {
                        let adjusted=n.rank-2.0*(value-threshold);
                        if adjusted<objective {
                            objective=adjusted;
                            selected=i;
                            fire=true;
                        }
                    }
                }
            }
        }

        let idx=beam[selected].first;
        let mv=MOVES[idx];
        self.last_move=idx;
        let n=&beam[selected];
        let mut controls=n.controls;
        for k in n.len..SAFE_H {
            controls[k]=controls[n.len-1];
        }
        self.previous_plan=Some(controls);
        Action::new(mv.0,mv.1,fire)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test] fn angles_and_shape() {
        assert!(heading(0.0).dist(V::new(0.0,-1.0))<1e-9);
        assert!((delta(5.0,355.0)-10.0).abs()<1e-9);
        let p=Pose{p:V::new(100.0,100.0),a:0.0};
        assert!(shape_dist(p,0.25,V::new(100.0,87.0))<0.0);
        assert!(shape_dist(p,0.25,V::new(108.0,87.0))>0.0);
    }
    #[test] fn ricochet_flips_normal() {
        let g=WallGrid::new(&[[10.0,-50.0,10.0,50.0]],0.5,20.0);
        let mut r=Ray{p:V::new(8.0,0.0),v:V::new(0.6,0.0),bounced:false};
        r.step(&g);assert!(r.bounced);assert!(r.v.x<0.0);assert!(r.p.x<9.5);
    }
    #[test] fn shot_has_arena_speed_and_muzzle() {
        let r=Ray::shot(Pose{p:V::default(),a:90.0},6.4);
        assert!((r.v.norm()*c::BULLETHITCHECKINTERVALS as f64-12.8).abs()<1e-9);
        assert!((r.p.x-MUZZLE).abs()<1e-9);
    }
    #[test] fn owner_grace_requires_ricochet_and_three_ticks() {
        assert!(!owner_can_be_hit(false,10));
        assert!(!owner_can_be_hit(true,2));
        assert!(owner_can_be_hit(true,3));
    }
    #[test] fn risk_order_is_lexicographic() {
        let node=|hit_at,rank|{let mut n=Node::root(Pose::default(),0);n.hit_at=hit_at;n.rank=rank;n};
        assert_eq!(node_cmp(&node(SAFE_H+1,100.0),&node(3,0.0)),std::cmp::Ordering::Less);
        assert_eq!(node_cmp(&node(8,100.0),&node(3,0.0)),std::cmp::Ordering::Less);
        assert_eq!(BLOCKS.iter().sum::<usize>(),H);
    }
    #[test] fn mode_filter_recovers_forward_motion() {
        let mut g=Game::new(17,2);
        g.wall_grid=Arc::new(WallGrid::new(&[],0.0,50.0));g.scale=50.0;g.frozen=false;
        let t=TankView{x:100.0,y:100.0,rotation:0.0,alive:true,forward_speed:4.0,backup_speed:2.5,turn_speed:10.0,display_scale:0.275,bullets_fired:0,trigger_released:true};
        let p=pose(&t);let q=advance(&mut g,p,&t,(1,0));
        let mut refresh=0.20;
        let w=update_modes(&mut g,p,q,&t,50.0,[1.0/MODE_COUNT as f64;MODE_COUNT],&mut refresh);
        assert!((q.p.y-96.0).abs()<1e-8);
        assert!(w[1]>w[0] && w[1]>w[6]);
        assert!((w.iter().sum::<f64>()-1.0).abs()<1e-10);
    }
    #[test] fn refresh_learns_switches() {
        let mut q=0.20;let mut prior=[0.0;MODE_COUNT];prior[0]=1.0;
        let mut same=[0.0;MODE_COUNT];same[0]=1.0;
        let _=posterior(prior,same,&mut q);assert!(q<0.20);
        let before=q;let mut changed=[0.0;MODE_COUNT];changed[6]=1.0;
        let w=posterior(prior,changed,&mut q);assert!(q>before);assert_eq!(w[6],1.0);
    }
    #[test] fn node_tracks_controls_and_poses() {
        let mut n=Node::root(Pose::default(),0);
        let p=Pose{p:V::new(4.0,5.0),a:10.0};n.push(p,3);
        assert_eq!(n.len,1);assert_eq!(n.controls[0],3);assert_eq!(n.path[1].p.x,4.0);
    }
}
