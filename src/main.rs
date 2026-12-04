use tank_ai::{bots::Idle, tournament};
fn main() {
    let mut args = std::env::args().skip(1);
    let n: u32 = args.next().map(|v| v.parse().expect("seed count")).unwrap_or(10);
    let seed: u32 = args.next().map(|v| v.parse().expect("start seed")).unwrap_or(12345);
    assert!(n > 0);
    println!("{:?}", tournament(n, seed, || Box::new(Idle), || Box::new(Idle)));
}
