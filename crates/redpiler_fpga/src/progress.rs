use mchprs_redpiler::backend::GraphContext;
use mchprs_simulation::backend::{Cancelled, CompileStep};
use std::time::Instant;
use tracing::info;

pub struct Progress<'a, 'b> {
    context: &'a mut GraphContext<'b>,
    stages: &'a [&'static str],
    started: usize,
    running: Option<(&'static str, Instant)>,
}

impl<'a, 'b> Progress<'a, 'b> {
    pub fn new(context: &'a mut GraphContext<'b>, stages: &'a [&'static str]) -> Progress<'a, 'b> {
        Progress {
            context,
            stages,
            started: 0,
            running: None,
        }
    }

    pub fn start(&mut self, stage: &'static str) -> Result<(), Cancelled> {
        debug_assert_eq!(self.stages.get(self.started).copied(), Some(stage));
        self.finish();
        self.running = Some((stage, Instant::now()));
        let completed = self.started;
        self.started += 1;
        self.context.report(CompileStep {
            name: stage,
            completed,
            total: self.stages.len(),
        })
    }

    pub fn finish(&mut self) {
        if let Some((stage, started)) = self.running.take() {
            info!("{stage} took {:.1?}", started.elapsed());
        }
    }

    pub fn is_cancelled(&self) -> bool {
        self.context.is_cancelled()
    }
}
