mod compiled;
mod world;

use super::compile::CompileJob;
use super::scoreboard::RedpilerStatus;
use super::world::PlotBlocks;
use super::Plot;
use mchprs_backends::BackendConfig;
use mchprs_blocks::BlockPos;
use mchprs_redstone::tick_queue::TickEntry;
use mchprs_save_data::plot_data::Tps;
use mchprs_simulation::layout::Layout;
use mchprs_simulation::ports::Role;
use mchprs_simulation::schedule::Schedule;
use mchprs_simulation::watch::Watch;
use mchprs_simulation::{Blocks, Capabilities, ChangeScope, Command, Event, Run, Running};
use rustc_hash::FxHashSet;
use std::mem;
use std::sync::Arc;
use std::time::{Duration, Instant};
use tracing::warn;

pub enum PlotSimulation {
    World(Schedule),
    Compiling(Compiling),
    Compiled(CompiledPlot),
}

impl PlotSimulation {
    pub fn is_editable(&self) -> bool {
        matches!(self, PlotSimulation::World(_))
    }

    pub fn is_compiling(&self) -> bool {
        matches!(self, PlotSimulation::Compiling(_))
    }

    pub(super) fn next_tick(&self) -> Option<Instant> {
        match self {
            PlotSimulation::World(schedule) => schedule.next_tick(),
            PlotSimulation::Compiling(_) | PlotSimulation::Compiled(_) => None,
        }
    }

    pub(super) fn halts_on_breakpoints(&self) -> bool {
        match self {
            PlotSimulation::Compiled(compiled) => compiled.capabilities.breakpoints,
            PlotSimulation::World(_) | PlotSimulation::Compiling(_) => true,
        }
    }

    pub(super) fn backend_without_settling(&self) -> Option<&str> {
        match self {
            PlotSimulation::Compiled(compiled) if !compiled.capabilities.settling => {
                Some(compiled.backend.name())
            }
            _ => None,
        }
    }

    pub(super) fn status(&self) -> (RedpilerStatus, bool) {
        match self {
            PlotSimulation::World(schedule) => (RedpilerStatus::Stopped, schedule.is_behind()),
            PlotSimulation::Compiling(compiling) => (
                RedpilerStatus::Compiling {
                    backend: compiling.backend.clone(),
                    step: compiling.job.step(),
                },
                false,
            ),
            PlotSimulation::Compiled(compiled) => (
                RedpilerStatus::Running {
                    backend: compiled.backend.clone(),
                },
                compiled.behind,
            ),
        }
    }
}

pub struct Compiling {
    backend: BackendConfig,
    job: CompileJob,
    before: Before,
    started: Instant,
}

pub struct CompiledPlot {
    backend: BackendConfig,
    layout: Layout,
    simulation: Box<dyn Running<Blocks>>,
    capabilities: Capabilities,
    before: Before,
    written: FxHashSet<BlockPos>,
    start_tick: u64,
    ticks: u64,
    behind: bool,
    observing: bool,
}

impl CompiledPlot {
    pub(super) fn layout(&self) -> &Layout {
        &self.layout
    }

    fn takes_input_at(&self, pos: BlockPos) -> bool {
        let component = self.layout.at(pos);
        component.is_some_and(|component| component.port == Some(Role::Input))
    }

    pub(super) fn watch(&mut self, watch: Watch<BlockPos>) {
        if self.capabilities.breakpoints {
            self.simulation.send(Command::Watch(watch));
        }
    }

    fn observe(&mut self) {
        if !self.observing {
            self.simulation.send(Command::Show(ChangeScope::Observed));
            self.observing = true;
        }
    }
}

struct Before {
    blocks: Arc<PlotBlocks>,
    ticks: Vec<TickEntry>,
}

impl Plot {
    fn target_run(&self) -> Option<Run> {
        if self.players.is_empty() {
            return None;
        }
        match self.tps {
            Tps::Unlimited => Some(Run::Unlimited),
            Tps::Limited(tps) => match Duration::try_from_secs_f64(1.0 / f64::from(tps)) {
                Err(_) => None,
                Ok(interval) if interval.is_zero() => Some(Run::Unlimited),
                Ok(interval) => Some(Run::Every(interval)),
            },
        }
    }

    pub(super) fn update_tick_rate(&mut self) {
        self.send_run(self.target_run());
    }

    pub(super) fn send_run(&mut self, run: Option<Run>) {
        let PlotSimulation::World(schedule) = &mut self.simulation else {
            if let PlotSimulation::Compiled(compiled) = &mut self.simulation {
                let command = run.map_or(Command::Pause, Command::Run);
                compiled.simulation.send(command);
            }
            return;
        };
        let mut events = Vec::new();
        match run {
            Some(run) => schedule.set(run, Instant::now(), &mut events),
            None => schedule.pause(&mut events),
        }
        self.handle_events(&events, 0);
    }

    pub(super) fn update_simulation(&mut self) {
        match self.simulation {
            PlotSimulation::World(_) => self.run_world_ticks(),
            PlotSimulation::Compiling(_) => self.poll_compile(),
            PlotSimulation::Compiled(_) => self.poll_simulation(),
        }
    }

    pub(super) fn send_world(&mut self) {
        let PlotSimulation::Compiled(compiled) = &mut self.simulation else {
            return self.publish_world();
        };
        compiled.observe();
        self.send_schedule.sent(Instant::now());
    }

    fn take_simulation(&mut self) -> PlotSimulation {
        let paused = PlotSimulation::World(Schedule::default());
        mem::replace(&mut self.simulation, paused)
    }

    fn record_ticks(&mut self, ticks: u64) {
        self.ticks += ticks;
        self.tick_history.record(ticks);
    }

    fn handle_events(&mut self, events: &[Event<BlockPos>], halt_tick_origin: u64) {
        for &event in events {
            match event {
                Event::RunFinished => self.advances.end(self.ticks, true),
                Event::RunInterrupted => self.advances.end(self.ticks, false),
                Event::Halted(hit) => {
                    self.halted = true;
                    self.set_paused();
                    self.report_halt(hit, halt_tick_origin + hit.tick);
                }
                Event::Refused(pos, error) => {
                    warn!("Redpiler refused an input: the block at {pos} {error}");
                }
                Event::Shown(_) => {}
            }
        }
    }
}
