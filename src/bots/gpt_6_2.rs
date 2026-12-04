//! GPT-6.2 entry: deterministic ricochet-aware receding-horizon controller.
//! All inputs come from the public Observation. The engine is never mutated.
use crate::{Action, Bot, Observation, TankView};
use kf_engine::{constants as c, maze::WallGrid, game::{
    HIT_POINTS_FRONT, HIT_POINTS_REAR, HIT_POINTS_LEFT, HIT_POINTS_RIGHT,
}};
use std::collections::VecDeque;

const H: usize = 20;
const BLOCK: usize = 4;
const WIDTH: usize = 12;
const SHOT_H: usize = 90;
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
    fn dist(self,b:Self)->f64 { self.sub(b).norm() }
}
fn heading(a:f64)->V { let r=(a-90.0).to_radians(); V::new(r.cos(),r.sin()) }
fn angle(v:V)->f64 { v.y.atan2(v.x).to_degrees()+90.0 }
fn delta(a:f64,b:f64)->f64 { (a-b+180.0).rem_euclid(360.0)-180.0 }

#[derive(Clone,Copy,Debug,Default)]
struct Pose { p:V, a:f64 }
fn pose(t:&TankView)->Pose { Pose{p:V::new(t.x,t.y),a:t.rotation} }
fn wall(g:&WallGrid,p:V)->bool { g.hit(p.x,p.y) }
fn valid(g:&WallGrid,p:Pose,s:f64)->bool {
    let (sn,co)=p.a.to_radians().sin_cos();
    for ring in [&HIT_POINTS_FRONT[..],&HIT_POINTS_REAR[..],&HIT_POINTS_LEFT[..],&HIT_POINTS_RIGHT[..]] {
        for &[x,y] in ring {
            if g.hit(p.p.x+s*(x*co-y*sn),p.p.y+s*(x*sn+y*co)) { return false; }
        }
    }
    true
}
/// Optimistic motion, then conservative substep/contact approximation.
/// The exact engine additionally resolves small overlaps and wall alignment.
fn advance(g:&WallGrid,p:Pose,t:&TankView,m:(i8,i8))->Pose {
    let mut q=p;
    let speed=if m.0>0 {t.forward_speed} else if m.0<0 {-t.backup_speed} else {0.0};
    let n=c::TANK_MOVE_STEPS;
    let da=t.turn_speed*m.1 as f64/n as f64;
    let ds=speed/n as f64;
    for _ in 0..n { q.a+=da; q.p=q.p.add(heading(q.a).mul(ds)); }
    if valid(g,q,t.display_scale) { return q; }
    q=p;
    for _ in 0..n {
        let mut r=q; r.a+=da;
        if valid(g,r,t.display_scale) { q=r; }
        let v=heading(q.a).mul(ds);
        r=q; r.p=r.p.add(v);
        if valid(g,r,t.display_scale) { q=r; continue; }
        // Try tangential contact movement instead of allowing penetration.
        let mut x=q; x.p.x+=0.8*v.x;
        let mut y=q; y.p.y+=0.8*v.y;
        let vx=valid(g,x,t.display_scale); let vy=valid(g,y,t.display_scale);
        if vx && (!vy || v.x.abs()>v.y.abs()) {q=x;} else if vy {q=y;}
    }
    q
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
    fn shot(p:Pose,scale:f64)->Self {
        let h=heading(p.a);
        Self{p:p.p.add(h.mul(scale*4.5/16.0)),
            v:h.mul(c::BULLETSPEED*scale/50.0/c::BULLETHITCHECKINTERVALS as f64),bounced:false}
    }
}

#[derive(Clone,Copy)]
struct Threat { p:V, weight:f64 }
type Forecast = Vec<Vec<Threat>>;
fn threats(g:&WallGrid,o:&Observation<'_>,enemy:&TankView)->Forecast {
    let mut f=vec![Vec::new();H+1];
    for b in o.bullets {
        let mut r=Ray{p:V::new(b.x,b.y),v:V::new(b.x_speed,b.y_speed),bounced:b.has_bounced};
        for i in 1..=H.min(b.lifetime.max(0) as usize) {
            r.step(g);
            if b.deadly==0 && (b.owner!=o.seat || r.bounced) { f[i].push(Threat{p:r.p,weight:1.0}); }
        }
    }
    // A small anticipatory cost for plausible next-tick enemy shots.
    if enemy.alive && enemy.bullets_fired<o.max_bullets {
        for offset in [-enemy.turn_speed,0.0,enemy.turn_speed] {
            let mut p=pose(enemy); p.a+=offset;
            let mut r=Ray::shot(p,o.scale);
            for i in 2..=H {
                r.step(g);
                f[i].push(Threat{p:r.p,weight:if offset==0.0 {0.14} else {0.06}});
            }
        }
    }
    f
}
fn danger(p:Pose,s:f64,scale:f64,ts:&[Threat])->f64 {
    let mut cost=0.0;
    for t in ts {
        if p.p.dist(t.p)>0.65*scale {continue;}
        let d=shape_dist(p,s,t.p)/scale;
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

/// Predict several possible enemy locations, allowing velocity decay and
/// left/right changes. Stop extrapolating at walls.
fn enemy_paths(g:&WallGrid,t:&TankView,vel:V,scale:f64)->Vec<Vec<Pose>> {
    let mut paths=Vec::new();
    let cap=t.forward_speed.max(0.01);
    let v=if vel.norm()>cap {vel.mul(cap/vel.norm())} else {vel};
    for mode in 0..5 {
        let mut p=pose(t);let mut path=vec![p];
        for k in 1..=SHOT_H {
            let (dv,da)=match mode {
                0=>(V::default(),0.0),
                1=>(v.mul((-0.025*k as f64).exp()),0.0),
                2=>(heading(p.a).mul(cap*0.72),-t.turn_speed*0.45),
                3=>(heading(p.a).mul(cap*0.72),t.turn_speed*0.45),
                _=>(heading(p.a).mul(cap*0.8),0.0),
            };
            let trial=Pose{p:p.p.add(dv),a:p.a+da};
            if valid(g,trial,t.display_scale){p=trial;}
            // Guard against numerical escape through geometry.
            if !p.p.x.is_finite() || p.p.dist(pose(t).p)>scale*30.0 {p=pose(t);}
            path.push(p);
        }
        paths.push(path);
    }
    paths
}
/// Probability proxy based on distinct trajectories, not a calibrated model.
/// A hit ends that hypothesis; near misses get a much smaller credit.
fn shot_value(g:&WallGrid,p:Pose,scale:f64,enemy:&TankView,paths:&[Vec<Pose>],
              own:&[Pose],own_scale:f64,limit:usize)->f64 {
    let mut ray=Ray::shot(p,scale);
    let weights=[0.25,0.32,0.14,0.14,0.15];
    let mut values=[0.0f64;5]; let mut self_risk=0.0f64;
    for i in 1..=limit.min(SHOT_H) {
        // Newly created projectile does not move in the firing tick.
        ray.step(g);
        let discount=1.0/(1.0+0.022*i as f64);
        for (j,path) in paths.iter().enumerate() {
            let ep=path[i.min(path.len()-1)];
            if ray.p.dist(ep.p)>scale*0.6 {continue;}
            let d=shape_dist(ep,enemy.display_scale,ray.p)/scale;
            let value=if d<=0.0 {discount} else if d<0.13 {0.28*discount*(1.0-d/0.13)}else{0.0};
            values[j]=values[j].max(value);
        }
        if ray.bounced && !own.is_empty() && i<=H {
            let q=own[(i+1).min(own.len()-1)];
            if ray.p.dist(q.p)<scale*0.65 {
                let d=shape_dist(q,own_scale,ray.p)/scale;
                if d<0.035 {
                    self_risk=self_risk.max(if d<=0.0 {2.5/(1.0+0.045*i as f64)}else{0.35});
                }
            }
        }
    }
    values.iter().zip(weights).map(|(v,w)|v*w).sum::<f64>()-self_risk
}

#[derive(Clone)]
struct Node { p:Pose, cost:f64, rank:f64, first:usize, path:Vec<Pose>, last:usize }
fn tactical(g:&WallGrid,n:&Nav,p:Pose,e:Pose,scale:f64,aim:Option<(f64,f64)>,live:bool,late:bool)->f64 {
    if !live {return 0.0;}
    let (way,d)=n.waypoint(p.p,e.p);
    let direct=clear(g,p.p,e.p,scale);
    let range=p.p.dist(e.p)/scale;
    let desired=if direct {if late {0.65}else{1.25}}else{0.0};
    let distance_cost=if direct {(range-desired).abs()*if range<0.5 {4.0}else{1.35}}else{d*1.45};
    let target_angle=angle(way.sub(p.p));
    let nav_heading=delta(p.a,target_angle).abs()/180.0;
    // Reverse is viable as well, so avoid excessive turn-in-place.
    let mut orient=nav_heading.min(0.30+(1.0-nav_heading)*0.6)*0.55;
    if let Some((a,q))=aim { orient+=delta(p.a,a).abs()/180.0*q*1.9; }
    distance_cost+orient
}

pub struct Gpt62 {
    grid:Option<WallGrid>,
    previous_enemy:Option<V>,
    velocity:V,
    aim:Option<(f64,f64)>,
    last_move:usize,
}
impl Default for Gpt62 {
    fn default()->Self { Self{grid:None,previous_enemy:None,velocity:V::default(),aim:None,last_move:0} }
}
impl Gpt62 { pub fn new()->Self {Self::default()} }

impl Bot for Gpt62 {
    fn decide(&mut self,o:&Observation<'_>)->Action {
        if o.tanks.len()!=2 || o.seat>=2 || o.scale<=0.0 {return Action::IDLE;}
        let me=&o.tanks[o.seat];let en=&o.tanks[1-o.seat];
        if !me.alive {return Action::IDLE;}
        if self.grid.is_none() || o.tick==0 {
            self.grid=Some(WallGrid::new(o.walls,o.wall_half_t,o.scale));
            self.previous_enemy=None;self.velocity=V::default();self.aim=None;self.last_move=0;
        }
        let g=self.grid.as_ref().unwrap();
        let p=pose(me);let e=pose(en);
        if let Some(prev)=self.previous_enemy {
            self.velocity=self.velocity.mul(0.45).add(e.p.sub(prev).mul(0.55));
        }
        self.previous_enemy=Some(e.p);
        let forecast=threats(g,o,en);
        let nav=Nav::new(g,o,e.p);
        let paths=if en.alive {enemy_paths(g,en,self.velocity,o.scale)}else{Vec::new()};
        if !en.alive {self.aim=None;}
        else if o.tick%5==0 {
            let mut best=(p.a,0.0f64);
            // Sample legal turn lattice and nearby exact direct angle.
            let direct=angle(e.p.sub(p.p));
            for a in (0..36).map(|i|p.a+10.0*i as f64).chain(std::iter::once(direct)) {
                let q=shot_value(g,Pose{p:p.p,a},o.scale,en,&paths,&[p;H+1],me.display_scale,SHOT_H)
                    -0.07*delta(a,p.a).abs()/180.0;
                if q>best.1 {best=(a,q);}
            }
            self.aim=if best.1>0.12 {Some(best)}else{None};
        }
        let mut beam=vec![Node{p,cost:0.0,rank:0.0,first:0,path:vec![p],last:self.last_move}];
        for depth in 0..H/BLOCK {
            let mut next=Vec::with_capacity(beam.len()*MOVES.len());
            for node in &beam {
                for (idx,&mv) in MOVES.iter().enumerate() {
                    let mut n=node.clone();
                    if depth==0 {n.first=idx;}
                    n.cost+=if idx==n.last {0.0}else{0.025};
                    n.last=idx;
                    for k in 1..=BLOCK {
                        let old=n.p;n.p=advance(g,n.p,me,mv);
                        let t=depth*BLOCK+k;
                        let risk=danger(n.p,me.display_scale,o.scale,&forecast[t]);
                        n.cost+=risk*(1.0-0.025*t as f64);
                        if mv.0!=0 && n.p.p.dist(old.p)<me.backup_speed*0.15 {n.cost+=0.06;}
                        // Stage cost maintains progress rather than just terminal proximity.
                        n.cost+=0.035*tactical(g,&nav,n.p,e,o.scale,self.aim,en.alive,o.tick>450);
                        n.path.push(n.p);
                    }
                    n.rank=n.cost+tactical(g,&nav,n.p,e,o.scale,self.aim,en.alive,o.tick>450);
                    next.push(n);
                }
            }
            next.sort_by(|a,b|a.rank.total_cmp(&b.rank));
            // Preserve diverse states to avoid wasting the beam on equivalent paths.
            let mut kept:Vec<Node>=Vec::with_capacity(WIDTH);
            for n in next {
                if kept.iter().any(|k| k.p.p.dist(n.p.p)<o.scale*0.07 && delta(k.p.a,n.p.a).abs()<8.0) {continue;}
                kept.push(n);if kept.len()>=WIDTH {break;}
            }
            if kept.is_empty(){break;} beam=kept;
        }
        let mut selected=0usize; let mut fire=false;
        let mut objective=beam[0].rank;
        if en.alive && me.trigger_released && me.bullets_fired<o.max_bullets {
            let threshold=if o.tick>480 {0.10}else if me.bullets_fired>=3 {0.25}else{0.16};
            for (i,n) in beam.iter().enumerate() {
                // A shot may justify a slightly different safe control path.
                // Never trade a large predicted collision cost for a shot.
                if n.rank>beam[0].rank+2.0 {continue;}
                let q=n.path[1];
                let value=shot_value(g,q,o.scale,en,&paths,&n.path,me.display_scale,SHOT_H);
                if value>threshold {
                    let adjusted=n.rank-2.0*(value-threshold);
                    if adjusted<objective {objective=adjusted;selected=i;fire=true;}
                }
            }
        }
        let idx=beam[selected].first;let mv=MOVES[idx];
        self.last_move=idx;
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
    #[test] fn shot_has_engine_speed() {
        let r=Ray::shot(Pose{p:V::default(),a:90.0},50.0);
        assert!((r.v.norm()*7.0-4.5).abs()<1e-9);
        assert!((r.p.x-50.0*4.5/16.0).abs()<1e-9);
    }
}
