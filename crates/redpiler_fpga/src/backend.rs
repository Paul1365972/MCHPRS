use crate::build_files::Build;
use crate::design::Design;
use crate::engine::FpgaEngine;
use crate::layout::ReadbackScope;
use crate::progress::Progress;
use crate::targets::{Target, DEFAULT_TARGET, TARGETS};
use mchprs_blocks::BlockPos;
use mchprs_redpiler::backend::{GraphBackend, GraphContext};
use mchprs_redpiler::circuit::{Circuit, NodeId};
use mchprs_redpiler::extract::ExtractOptions;
use mchprs_redpiler::graph_simulation;
use mchprs_redpiler::passes::Pass;
use mchprs_redpiler_phase::backend::{PhaseBackend, IO_ONLY};
use mchprs_simulation::backend::{Backend, CompileContext, CompileError, Source};
use mchprs_simulation::layout::Layout;
use mchprs_simulation::Simulation;
use mchprs_syntax::flag::{Flag, FlagValues};
use std::sync::LazyLock;

static ALL_FLAGS: LazyLock<Vec<Flag>> = LazyLock::new(|| {
    let mut flags = PhaseBackend.flags().to_vec();
    for target in TARGETS {
        flags.push(target.switch());
        flags.extend_from_slice(target.flags());
    }
    flags
});

#[derive(Debug, Clone, Copy, Default)]
pub struct FpgaBackend;

impl Backend for FpgaBackend {
    fn name(&self) -> &str {
        "fpga"
    }

    fn flags(&self) -> &[Flag] {
        &ALL_FLAGS
    }

    fn compile(
        &self,
        source: &Source<'_>,
        flags: &FlagValues,
        context: &mut CompileContext<'_>,
    ) -> Result<(Box<dyn Simulation<BlockPos>>, Layout), CompileError> {
        graph_simulation::compile(self, source, flags, context)
    }
}

impl GraphBackend for FpgaBackend {
    fn extract_options(&self, flags: &FlagValues) -> ExtractOptions {
        PhaseBackend.extract_options(flags)
    }

    fn passes(&self, flags: &FlagValues) -> Vec<Box<dyn Pass>> {
        PhaseBackend.passes(flags)
    }

    fn build(
        &self,
        circuit: &Circuit,
        flags: &FlagValues,
        context: &mut GraphContext<'_>,
    ) -> Result<Box<dyn Simulation<NodeId>>, CompileError> {
        let target = select_target(flags)?;
        let scope = match flags.is_on(&IO_ONLY) {
            true => ReadbackScope::Observed,
            false => ReadbackScope::All,
        };
        let mut stages = vec!["Lowering"];
        stages.extend_from_slice(target.stages());
        stages.push("Checking circuit");
        let mut progress = Progress::new(context, &stages);

        progress.start("Lowering")?;
        let design = Design::new(circuit, scope)?;
        let mut build = Build::new(&design, target.sources())?;
        let session = match target.bring_up(&build, flags, &mut progress) {
            Ok(session) => session,
            Err(error) => return Err(build.keep_on_failure(error)),
        };
        let keep_alive = session.keep_build_dir.then(|| build.into_directory());

        progress.start("Checking circuit")?;
        let engine = FpgaEngine::connect(session, keep_alive, circuit, design)?;
        progress.finish();
        Ok(Box::new(engine))
    }
}

fn select_target(flags: &FlagValues) -> Result<&'static dyn Target, CompileError> {
    let selected = TARGETS
        .iter()
        .copied()
        .find(|target| flags.is_on(&target.switch()))
        .unwrap_or(DEFAULT_TARGET);
    for &target in TARGETS {
        if target.switch() == selected.switch() {
            continue;
        }
        for flag in target.flags() {
            if flags.contains(flag) {
                return Err(CompileError::Unsupported(format!(
                    "--{} is only used with --{}",
                    flag.name(),
                    target.switch().name()
                )));
            }
        }
    }
    Ok(selected)
}
