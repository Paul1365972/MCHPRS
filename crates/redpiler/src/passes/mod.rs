pub mod coalesce;
pub mod constant_coalesce;
pub mod constant_fold;
pub mod prune_orphans;
pub mod sort_links;

use crate::graph::Graph;
use std::fmt;

pub trait Pass: fmt::Debug + Sync {
    fn name(&self) -> &'static str;

    fn run(&self, graph: &mut Graph);
}

pub fn all() -> Vec<Box<dyn Pass>> {
    vec![
        Box::new(constant_fold::ConstantFold),
        Box::new(constant_coalesce::ConstantCoalesce),
        Box::new(prune_orphans::PruneOrphans),
        Box::new(sort_links::SortLinks),
        Box::new(coalesce::Coalesce),
    ]
}
