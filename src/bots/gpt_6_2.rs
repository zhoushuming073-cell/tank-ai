//! GPT-6.2 entry: deterministic ricochet-aware receding-horizon controller.
//! All inputs come from the public Observation. The engine is never mutated.
use crate::{Action, Bot, Observation, TankView};
use kf_engine::{constants as c, maze::WallGrid, game::{Game, tank_update}};
use std::sync::Arc;
use std::collections::VecDeque;

const H: usize = 24;
const BLOCKS: [usize;7] = [1,3,4,4,4,4,4];
const WIDTH: usize = 16;
const TAIL: usize = 8;
const SAFE_H: usize = H + TAIL;
const MODE_COUNT: usize = 9;
const AIM_MAX_DELAY: usize = 18;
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
    fn shot(p:Pose,scale:f64)->Self {
        let h=heading(p.a);
        Self{p:p.p.add(h.mul(scale*4.5/16.0)),
            v:h.mul(c::BULLETSPEED*scale/50.0/c::BULLETHITCHECKINTERVALS as f64),bounced:false}
    }
}

#[derive(Clone,Copy)]
struct Threat { p:V, weight:f64 }
type Forecast = Vec<Vec<Threat>>;
fn threats(g:&WallGrid,o:&Observation<'_>,enemy:&TankView,paths:&[Vec<Pose>],weights:&[f64;MODE_COUNT])->Forecast {
    let mut f=vec![Vec::new();SAFE_H+1];
    for b in o.bullets {
        let mut r=Ray{p:V::new(b.x,b.y),v:V::new(b.x_speed,b.y_speed),bounced:b.has_bounced};
        for i in 1..=SAFE_H.min(b.lifetime.max(0) as usize) {
            r.step(g);
            if b.deadly==0 && (b.owner!=o.seat || r.bounced) { f[i].push(Threat{p:r.p,weight:1.0}); }
        }
    }
    // Scenarios use the actual post-motion muzzle position. A held trigger
    // must first release, so the earliest new projectile is one tick later.
    if enemy.alive && enemy.bullets_fired<o.max_bullets {
        let fire_tick=if enemy.trigger_released {1}else{2};
        for (mode,path) in paths.iter().enumerate() {
            let mut r=Ray::shot(path[fire_tick],o.scale);
            let weight=0.30*(0.65*weights[mode]+0.35/MODE_COUNT as f64);
            for i in fire_tick+1..=SAFE_H {
                r.step(g);
                f[i].push(Threat{p:r.p,weight});
            }
        }
    }
    f
}
fn danger(p:Pose,s:f64,scale:f64,ts:&[Threat])->f64 {
    let mut cost=0.0;
    for t in ts {
        if p.p.dist2(t.p)>(0.65*scale).powi(2) {continue;}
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

/// Model scenarios include reverse and turn-in-place, not merely forward motion.
/// After eight ticks the sustained-turn scenario straightens; the low-probability
/// alternatives are kept to hedge against adversarial mode switches.
fn enemy_paths(scratch:&mut Game,t:&TankView)->Vec<Vec<Pose>> {
    let mut paths=Vec::with_capacity(MODE_COUNT);
    for &m in &MOVES {
        let mut p=pose(t);let mut path=vec![p];
        for k in 1..=SHOT_H+1+AIM_MAX_DELAY {
            let u=if k<=8 {m}else{(m.0,0)};
            // Stationary fixed points under the straightened control can
            // be filled without repeating the same exact physics transition.
            let old=p;p=advance(scratch,p,t,u);
            path.push(p);
            if k>8 && p.p.dist2(old.p)==0.0 && delta(p.a,old.a)==0.0 {
                path.resize(SHOT_H+2+AIM_MAX_DELAY,p);break;
            }
        }
        paths.push(path);
    }
    paths
}

/// Discounted first-hit objective over a mixed posterior and broad scenario prior.
/// A projectile is consumed on a hit, so later contacts in that scenario do not count.
/// Known self-hits during the planned movement prefix disqualify the shot.
fn shot_value(g:&WallGrid,p:Pose,scale:f64,enemy:&TankView,paths:&[Vec<Pose>],
              weights:&[f64;MODE_COUNT],own:&[Pose],own_scale:f64,limit:usize,delay:usize)->f64 {
    let mut ray=Ray::shot(p,scale);
    let mut values=[0.0f64;MODE_COUNT];
    let mut hit=[false;MODE_COUNT];
    let mut self_risk=0.0f64;
    for i in 1..=limit.min(SHOT_H) {
        ray.step(g);
        let discount=1.0/(1.0+0.032*i as f64);
        if ray.bounced && i+1<own.len() {
            let q=own[i+1];
            if ray.p.dist2(q.p)<(scale*0.65).powi(2) {
                let d=shape_dist(q,own_scale,ray.p)/scale;
                if d<=0.0 {return -3.0;}
                if d<0.065 {self_risk=self_risk.max(0.50*(1.0-d/0.065));}
            }
        }
        for (j,path) in paths.iter().enumerate() {
            if hit[j] {continue;}
            // The target already moved on the firing tick.
            let ep=path[(i+1+delay).min(path.len()-1)];
            if ray.p.dist2(ep.p)>(scale*0.65).powi(2) {continue;}
            let d=shape_dist(ep,enemy.display_scale,ray.p)/scale;
            if d<=0.0 {values[j]=discount;hit[j]=true;}
            else if d<0.12 {values[j]=values[j].max(0.18*discount*(1.0-d/0.12));}
        }
        if hit.iter().all(|&v|v) {break;}
    }
    let score:f64=values.iter().zip(weights).map(|(v,w)|v*(0.65*w+0.35/MODE_COUNT as f64)).sum();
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
    ts.iter().any(|t|t.weight>=1.0 && p.p.dist2(t.p)<(0.65*scale).powi(2) && shape_dist(p,s,t.p)<=0.0)
}
fn node_cmp(a:&Node,b:&Node)->std::cmp::Ordering {
    b.hit_at.cmp(&a.hit_at).then_with(||a.rank.total_cmp(&b.rank))
}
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
    scratch:Option<Game>,
    previous_enemy:Option<Pose>,
    modes:[f64;MODE_COUNT],
    aim:Option<(f64,f64)>,
    last_move:usize,
    refresh:f64,
    previous_plan:Option<[usize;SAFE_H]>,
}
impl Default for Gpt62 {
    fn default()->Self { Self{scratch:None,previous_enemy:None,modes:[1.0/MODE_COUNT as f64;MODE_COUNT],aim:None,last_move:0,refresh:0.20,previous_plan:None} }
}
impl Gpt62 { pub fn new()->Self {Self::default()} }

impl Bot for Gpt62 {
    fn decide(&mut self,o:&Observation<'_>)->Action {
        if o.tanks.len()!=2 || o.seat>=2 || o.scale<=0.0 {return Action::IDLE;}
        let me=&o.tanks[o.seat];let en=&o.tanks[1-o.seat];
        if !me.alive {return Action::IDLE;}
        if self.scratch.is_none() || o.tick==0 {
            let mut local=Game::new(0x4d5043,2);
            local.wall_grid=Arc::new(WallGrid::new(o.walls,o.wall_half_t,o.scale));
            local.scale=o.scale;
            local.frozen=false;
            self.scratch=Some(local);
            self.previous_enemy=None;self.modes=[1.0/MODE_COUNT as f64;MODE_COUNT];self.aim=None;self.last_move=0;self.refresh=0.20;self.previous_plan=None;
        }
        let scratch=self.scratch.as_mut().unwrap();
        let grid=scratch.wall_grid.clone();
        let g=grid.as_ref();
        let p=pose(me);let e=pose(en);
        if en.alive {
            if let Some(prev)=self.previous_enemy {
                self.modes=update_modes(scratch,prev,e,en,o.scale,self.modes,&mut self.refresh);
            }
        }
        self.previous_enemy=Some(e);
        let nav=Nav::new(g,o,e.p);
        let paths=if en.alive {enemy_paths(scratch,en)}else{Vec::new()};
        let forecast=threats(g,o,en,&paths,&self.modes);
        if !en.alive {self.aim=None;}
        else if o.tick%5==0 {
            let mut best=(p.a,0.0f64);
            // Score headings reached by legal turns, including target motion
            // during the turn. Avoid treating a 180-degree turn as instant.
            for direction in [-1i8,1] {
                let mut q=p;
                for delay in 0..=AIM_MAX_DELAY {
                    if delay>0 {q=advance(scratch,q,me,(0,direction));}
                    if direction==1 && delay==0 {continue;}
                    let value=shot_value(g,q,o.scale,en,&paths,&self.modes,&[q;H+1],me.display_scale,SHOT_H,delay)
                        /(1.0+0.045*delay as f64);
                    if value>best.1 {best=(q.a,value);}
                }
            }
            self.aim=if best.1>0.10 {Some(best)}else{None};
        }
        let mut beam=vec![Node::root(p,self.last_move)];
        let mut elapsed=0;
        for (depth,&block) in BLOCKS.iter().enumerate() {
            let mut next=Vec::with_capacity(beam.len()*MOVES.len());
            for node in &beam {
                for (idx,&mv) in MOVES.iter().enumerate() {
                    let mut n=node.clone();
                    if depth==0 {n.first=idx;}
                    n.cost+=if idx==n.last {0.0}else{0.025};
                    n.last=idx;
                    let mut tc=0.0;
                    for k in 1..=block {
                        let old=n.p;let q=advance(scratch,n.p,me,mv);n.push(q,idx);
                        let t=elapsed+k;
                        if known_hit(n.p,me.display_scale,o.scale,&forecast[t]) {n.hit_at=n.hit_at.min(t);}
                        let risk=danger(n.p,me.display_scale,o.scale,&forecast[t]);
                        n.cost+=risk*(1.0-0.025*t as f64);
                        if mv.0!=0 && n.p.p.dist(old.p)<me.backup_speed*0.15 {n.cost+=0.06;}
                        // Stage cost maintains progress rather than just terminal proximity.
                        if k==block {tc=tactical(g,&nav,n.p,e,o.scale,self.aim,en.alive,o.tick>450);n.cost+=0.035*block as f64*tc;}
                    }
                    n.rank=n.cost+tc;
                    next.push(n);
                }
            }
            next.sort_by(node_cmp);
            elapsed+=block;
            // Preserve diverse states to avoid wasting the beam on equivalent paths.
            let mut kept:Vec<Node>=Vec::with_capacity(WIDTH);
            for n in next {
                if kept.iter().any(|k| k.first==n.first && k.p.p.dist(n.p.p)<o.scale*0.07 && delta(k.p.a,n.p.a).abs()<8.0) {continue;}
                kept.push(n);if kept.len()>=WIDTH {break;}
            }
            if kept.is_empty(){break;} beam=kept;
        }
        // Re-evaluate the shifted winning plan under the NEW observation.
        // Keep it as an extra candidate even if ordinary beam pruning would
        // discard its intermediate states. It never bypasses the risk order.
        if let Some(previous)=self.previous_plan {
            let mut n=Node::root(p,self.last_move);
            n.first=previous[1];
            let mut tick=0;
            for &block in &BLOCKS {
                for _ in 0..block {
                    let idx=previous[tick+1];let mv=MOVES[idx];
                    if idx!=n.last {n.cost+=0.025;}
                    n.last=idx;
                    let old=n.p;let q=advance(scratch,n.p,me,mv);n.push(q,idx);
                    tick+=1;
                    if known_hit(n.p,me.display_scale,o.scale,&forecast[tick]) {n.hit_at=n.hit_at.min(tick);}
                    n.cost+=danger(n.p,me.display_scale,o.scale,&forecast[tick])*(1.0-0.025*tick as f64);
                    if mv.0!=0 && n.p.p.dist(old.p)<me.backup_speed*0.15 {n.cost+=0.06;}
                }
                let tc=tactical(g,&nav,n.p,e,o.scale,self.aim,en.alive,o.tick>450);
                n.cost+=0.035*block as f64*tc;n.rank=n.cost+tc;
            }
            beam.push(n);beam.sort_by(node_cmp);
        }
        // Terminal viability screen: require a feasible constant-control
        // escape continuation, rather than ending the horizon next to a
        // projectile that will arrive just outside it.
        if forecast[H+1..].iter().any(|ts| ts.iter().any(|t| t.weight>=1.0)) {
            for node in &mut beam {
                let mut best:Option<Node>=None;
                for (idx,&mv) in MOVES.iter().enumerate() {
                    let mut n=node.clone();
                    for t in H+1..=SAFE_H {
                        let q=advance(scratch,n.p,me,mv);n.push(q,idx);
                        if known_hit(n.p,me.display_scale,o.scale,&forecast[t]) {n.hit_at=n.hit_at.min(t);}
                        n.cost+=0.35*danger(n.p,me.display_scale,o.scale,&forecast[t]);
                    }
                    n.rank=node.rank+(n.cost-node.cost);
                    if best.as_ref().map_or(true,|b|node_cmp(&n,b).is_lt()){best=Some(n);}
                }
                if let Some(n)=best {*node=n;}
            }
            beam.sort_by(node_cmp);
        }
        let mut selected=0usize; let mut fire=false;
        let mut objective=beam[0].rank;
        if en.alive && me.trigger_released && me.bullets_fired<o.max_bullets {
            let threshold=if o.tick>480 {0.10}else if me.bullets_fired>=3 {0.25}else{0.16};
            for (i,n) in beam.iter().enumerate() {
                // A shot may justify a slightly different safe control path.
                // Never trade a large predicted collision cost for a shot.
                if n.hit_at<beam[0].hit_at || n.rank>beam[0].rank+2.0 {continue;}
                let q=n.path[1];
                let value=shot_value(g,q,o.scale,en,&paths,&self.modes,&n.path[..=n.len],me.display_scale,SHOT_H,0);
                if value>threshold {
                    let adjusted=n.rank-2.0*(value-threshold);
                    if adjusted<objective {objective=adjusted;selected=i;fire=true;}
                }
            }
        }
        let idx=beam[selected].first;let mv=MOVES[idx];
        self.last_move=idx;
        let n=&beam[selected];
        let mut controls=n.controls;
        for k in n.len..SAFE_H {controls[k]=controls[n.len-1];}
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
    #[test] fn shot_has_engine_speed() {
        let r=Ray::shot(Pose{p:V::default(),a:90.0},50.0);
        assert!((r.v.norm()*7.0-4.5).abs()<1e-9);
        assert!((r.p.x-50.0*4.5/16.0).abs()<1e-9);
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
