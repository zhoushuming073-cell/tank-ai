use crate::{Action, Bot, Observation};
pub struct Idle;
impl Bot for Idle {
    fn decide(&mut self, _: &Observation<'_>) -> Action { Action::IDLE }
}

#[cfg(test)]
pub mod kimi;
