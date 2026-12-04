pub mod melee;
pub mod package;
pub mod protocol;
pub mod series;
pub mod spectator;
mod worker;

pub const ARENA_VERSION: &str = env!("CARGO_PKG_VERSION");
pub const ENGINE_COMMIT: &str = "6396e4d1dd6425d420016af772ea1eb28e130aeb";
