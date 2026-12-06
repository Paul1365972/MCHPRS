use crate::layout::StateLayout;
use crate::link::Link;
use crate::protocol::{Contents, Mode, Readout, Request, HEADER_WORDS};
use crate::running;
use crate::targets::{ClockPace, Session};
use crate::verilog::Design;
use anyhow::{anyhow, bail, ensure, Context};
use mchprs_redpiler::circuit::{Circuit, InputKinds, NodeId};
use mchprs_redpiler::graph::NodeState;
use mchprs_redpiler::nodes::{Changes, Snapshot};
use mchprs_redstone::input::Input;
use mchprs_simulation::input::ApplyInputError;
use mchprs_simulation::readback::Readback;
use mchprs_simulation::ticks::{Ran, SimulationError, Stop};
use mchprs_simulation::watch::Watch;
use mchprs_simulation::{Capabilities, ChangeScope, End, Running, Simulation};
use std::collections::BTreeSet;
use std::mem;
use std::thread;
use std::time::Duration;
use tempfile::TempDir;

#[derive(Debug)]
pub struct FpgaEngine {
    link: Box<dyn Link>,
    _keep_alive: Option<TempDir>,
    build_id: u32,
    layout: StateLayout,
    input_kinds: InputKinds,
    observed: Vec<bool>,
    unobserved_notes: BTreeSet<NodeId>,
    reported_states: Vec<NodeState>,
    unreported: Changes,
    clock_hertz: f64,
    clock_pace: ClockPace,
    ticks: u64,
    broken: bool,
}

impl FpgaEngine {
    pub fn connect(
        session: Session,
        keep_alive: Option<TempDir>,
        circuit: &Circuit,
        design: &Design,
    ) -> Result<FpgaEngine, SimulationError> {
        let initial = circuit.initial();
        let mut engine = FpgaEngine {
            link: session.link,
            _keep_alive: keep_alive,
            build_id: design.build_id,
            layout: design.layout.clone(),
            input_kinds: circuit.input_kinds(),
            observed: circuit
                .ids()
                .map(|node| circuit.node(node).observed)
                .collect(),
            unobserved_notes: BTreeSet::new(),
            reported_states: initial.states.iter().map(|state| state.shown()).collect(),
            unreported: Changes::default(),
            clock_hertz: session.clock_hertz,
            clock_pace: session.clock_pace,
            ticks: 0,
            broken: false,
        };
        let readout = engine.exchange(Request::Read(Contents::Shown))?;
        ensure!(
            readout.ticks == 0,
            "the board is already at tick {} instead of 0; reprogram it before connecting",
            readout.ticks
        );
        let shown = engine.layout.decode_shown(&readout.state)?;
        let shows_initial_states = shown
            .states
            .iter()
            .all(|&(node, state)| state == engine.reported_states[node.index()]);
        let holds_initial_state = match engine.read_snapshot()? {
            Readback::Complete(mut snapshot) => {
                let mut expected_ticks = initial.pending_ticks;
                snapshot.pending_ticks.sort();
                expected_ticks.sort();
                (snapshot.states, snapshot.pending_ticks) == (initial.states, expected_ticks)
            }
            Readback::Incomplete => true,
        };
        ensure!(
            shows_initial_states && holds_initial_state,
            "the board does not start in the state of the circuit"
        );
        Ok(engine)
    }

    pub fn clock_hertz(&self) -> f64 {
        self.clock_hertz
    }

    pub fn run_time(&self, ticks: u64) -> Duration {
        if self.clock_pace == ClockPace::Simulated {
            return Duration::ZERO;
        }
        Duration::try_from_secs_f64(ticks as f64 / self.clock_hertz).unwrap_or(Duration::MAX)
    }

    pub fn set_mode(&mut self, mode: Mode) -> Result<(), SimulationError> {
        let readout = self.exchange(Request::Run(mode))?;
        self.ticks = readout.ticks;
        Ok(())
    }

    fn exchange(&mut self, request: Request) -> anyhow::Result<Readout> {
        ensure!(!self.broken, "the board link failed an earlier exchange");
        let state_words = self.layout.words(request.contents());
        let mut reply = vec![0u32; HEADER_WORDS + state_words];
        let result = self
            .link
            .exchange(request.encode(), &mut reply)
            .with_context(|| format!("the board did not answer {request:?}"))
            .and_then(|()| Readout::decode(&reply))
            .and_then(|readout| {
                ensure!(
                    readout.build_id == self.build_id,
                    "the board holds build {:08x}, not {:08x}",
                    readout.build_id,
                    self.build_id
                );
                Ok(readout)
            });
        if result.is_err() {
            self.broken = true;
        }
        result
    }

    fn record_shown(&mut self, readout: &Readout) -> Result<(), SimulationError> {
        self.ticks = readout.ticks;
        let words = self.layout.words(Contents::Shown);
        let state = readout
            .state
            .get(..words)
            .ok_or_else(|| anyhow!("the shown state is missing"))?;
        let shown = self.layout.decode_shown(state)?;
        for (node, state) in shown.states {
            let reported = &mut self.reported_states[node.index()];
            if self.observed[node.index()] && state != *reported {
                self.unreported.states.push((node, state));
                *reported = state;
            }
        }
        for node in shown.played_note_blocks {
            match self.observed[node.index()] {
                true => self.unreported.played_note_blocks.push(node),
                false => _ = self.unobserved_notes.insert(node),
            }
        }
        Ok(())
    }

    pub fn take_changes(&mut self) -> Changes {
        let mut changes = mem::take(&mut self.unreported);
        changes.played_note_blocks.sort();
        changes.played_note_blocks.dedup();
        changes
    }

    pub fn read_snapshot(&mut self) -> Result<Readback<Snapshot>, SimulationError> {
        if !self.layout.is_complete() {
            return Ok(Readback::Incomplete);
        }
        let readout = self.exchange(Request::Read(Contents::All))?;
        let snapshot = self.layout.decode_snapshot(&readout.state)?;
        self.record_shown(&readout)?;
        Ok(Readback::Complete(snapshot))
    }

    pub fn has_pending_ticks(&mut self) -> Result<bool, SimulationError> {
        let Readback::Complete(snapshot) = self.read_snapshot()? else {
            bail!("this FPGA circuit cannot report pending ticks");
        };
        Ok(!snapshot.pending_ticks.is_empty())
    }
}

impl Simulation<NodeId> for FpgaEngine {
    fn capabilities(&self) -> Capabilities {
        Capabilities {
            breakpoints: false,
            settling: self.layout.is_complete(),
            write_back: self.layout.is_complete(),
        }
    }

    fn ticks(&self) -> u64 {
        self.ticks
    }

    fn run(&mut self, ticks: u64) -> Result<Ran, SimulationError> {
        self.set_mode(Mode::counted(ticks)?)?;
        let start = self.ticks;
        thread::sleep(self.run_time(ticks));
        while self.ticks.wrapping_sub(start) < ticks {
            let readout = self.exchange(Request::Read(Contents::Shown))?;
            self.record_shown(&readout)?;
        }
        Ok(Ran { ticks, stop: None })
    }

    fn settle(&mut self, limit: u64) -> Result<Ran, SimulationError> {
        let mut ticks = 0;
        let mut chunk = 1;
        loop {
            if !self.has_pending_ticks()? {
                return Ok(Ran {
                    ticks,
                    stop: Some(Stop::Settled),
                });
            }
            if ticks == limit {
                return Ok(Ran { ticks, stop: None });
            }
            chunk = chunk.min(limit - ticks);
            self.run(chunk)?;
            ticks += chunk;
            chunk = chunk.saturating_mul(2);
        }
    }

    fn apply_input(&mut self, node: NodeId, input: Input) -> Result<(), ApplyInputError> {
        self.input_kinds.accept(node, input)?;
        let readout = self.exchange(Request::ApplyInput {
            node: node.index() as u32,
            input,
        })?;
        Ok(self.record_shown(&readout)?)
    }

    fn watch(&mut self, _: Watch<NodeId>) -> Result<(), SimulationError> {
        Ok(())
    }

    fn show(&mut self, scope: ChangeScope, changes: &mut Changes) -> Result<(), SimulationError> {
        if scope == ChangeScope::All
            && let Readback::Complete(snapshot) = self.read_snapshot()?
        {
            for (index, state) in snapshot.states.into_iter().enumerate() {
                let reported = &mut self.reported_states[index];
                if state.shown() != *reported {
                    *reported = state.shown();
                    self.unreported.states.push((NodeId::new(index), state));
                }
            }
            let notes = mem::take(&mut self.unobserved_notes);
            self.unreported.played_note_blocks.extend(notes);
        } else {
            let readout = self.exchange(Request::Read(Contents::Shown))?;
            self.record_shown(&readout)?;
        }
        changes.extend([self.take_changes()]);
        Ok(())
    }

    fn read(&mut self) -> Result<Readback<Snapshot>, SimulationError> {
        self.read_snapshot()
    }

    fn stop(mut self: Box<Self>) -> Result<End<NodeId>, SimulationError> {
        let state = self.read_snapshot()?;
        let mut changes = Changes::default();
        self.show(ChangeScope::Observed, &mut changes)?;
        Ok(End { changes, state })
    }

    fn start(self: Box<Self>) -> Result<Box<dyn Running<NodeId>>, SimulationError> {
        running::start(*self)
    }
}
