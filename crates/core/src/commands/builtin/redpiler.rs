use crate::commands::context::ExecutionContext;
use crate::commands::define::Command;
use crate::commands::error::{CommandError, CommandResult};
use crate::commands::registry::CommandRegistry;
use crate::config::Backends;
use mchprs_backends::BackendConfig;
use mchprs_syntax::flag::{Flag, FlagValues};

const RESTORE: Flag = Flag::switch(
    "restore",
    Some('r'),
    "Return the plot to its state before compiling",
);

pub(super) fn register_commands(registry: &mut CommandRegistry, backends: Backends) {
    let mut compile = compile_command("compile", backends.default).alias("c");
    for backend in backends.all {
        let name = backend.name().to_owned();
        compile = compile.subcommand(compile_command(&name, backend));
    }

    let mut reset = Command::new("reset").alias("r");
    let restore = reset.flag(RESTORE);
    let reset = reset.executes(move |ctx| {
        let restore = ctx.get(restore);
        ctx.plot_mut().stop_redpiler(restore);
        ctx.reply("Redpiler has been reset.")
    });

    registry.register(
        Command::new("redpiler")
            .alias("rp")
            .subcommand(compile)
            .subcommand(reset),
    );
}

fn compile_command(name: &str, backend: BackendConfig) -> Command {
    let mut compile = Command::new(name);
    let flags = compile.flags_from(backend.accepted_flags());
    compile.executes(move |ctx| {
        let flags = ctx.get(flags);
        exec_compile(ctx, &backend, flags)
    })
}

fn exec_compile(
    ctx: &mut ExecutionContext<'_>,
    backend: &BackendConfig,
    flags: FlagValues,
) -> CommandResult<()> {
    let backend = backend.with_flags(flags);
    let name = backend.name().to_owned();
    ctx.plot_mut().stop_redpiler(false);
    ctx.plot_mut()
        .start_redpiler(backend)
        .map_err(|error| CommandError::runtime(error.to_string()))?;
    ctx.reply(&format!("Compiling for the {name} backend..."))
}
