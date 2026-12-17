# fpga

The `fpga` backend runs the [graph](../Circuits.md) of a plot as a digital circuit on a Digilent Basys 3 board, on an Alveo card, or in Verilator.
It translates the graph to SystemVerilog, builds and programs a bitstream, and controls the board over its serial port or through XRT.

[Semantics](../Semantics.md#compiled-plots) lists how every compiled plot differs from vanilla. This page covers what is specific to `fpga`.

## Setup

The backend is behind the `fpga` feature, which is off by default: `cargo build --release --features fpga`.
With `--simulate` it needs Yosys, Verilator, `make` and a C++ compiler on the `PATH`.
On a Basys 3 it runs these tools from the `PATH`:

| Tool | For |
| --- | --- |
| Yosys | Composing the tick, synthesis |
| `nextpnr-himbaechel` of [openXC7](https://github.com/openXC7) | Place and route |
| `fasm2frames` and `xc7frames2bit` of prjxray | The bitstream |
| openFPGALoader | Programming the board |

`PRJXRAY_DB_DIR` names the directory of the prjxray database.
`NEXTPNR_XILINX_CHIPDB_DIR` names the directory of nextpnr's chip database `chipdb-xc7a50t.bin`, if nextpnr was installed without it.
The Basys 3's XC7A35T uses the die of the XC7A50T, so the tools take the database of that chip.
A small plot compiles for the board in about a quarter of a minute, a CPU of five thousand components in four to five minutes.

### Alveo cards

`--xrt` runs the circuit as an RTL kernel in the XRT shell of an Alveo U55C, U280 or U250.
`--platform` names the Vitis platform of the card, such as `xilinx_u55c_gen3x16_xdma_3_202210_1`.

| Machine | Does | Needs on the `PATH` |
| --- | --- | --- |
| This one | Composes the tick | Yosys |
| Build host | Builds the `.xclbin` | Vivado, `v++`, `xclbinutil` |
| Board host | Loads the `.xclbin` and passes requests to the kernel, through a bridge program | `g++`, which compiles the bridge against XRT once |

Both hosts are this machine, unless `--build-host` or `--board-host` names an ssh destination.
`ssh` and `scp` have to log in to a destination without asking; a shared connection (`ControlMaster`) saves a login for every step.

| Variable | For |
| --- | --- |
| `MCHPRS_XRT_DIRECTORY` | The directory that keeps the builds, which both hosts share at the same path. |
| `MCHPRS_XRT_SETUP` | Shell commands that put the tools on the `PATH` of a host and set `XILINX_XRT`, such as `source /opt/xilinx/xrt/setup.sh`. Leave it out if the hosts start with both. |

```sh
export MCHPRS_XRT_DIRECTORY=/scratch/mchprs
export MCHPRS_XRT_SETUP='source /tools/Xilinx/Vitis/2024.2/settings64.sh && source /opt/xilinx/xrt/setup.sh'
rilc run script.toml -b "fpga -o -i --xrt --platform=xilinx_u55c_gen3x16_xdma_3_202210_1 --build-host=build --board-host=board"
```

The kernel runs on the first kernel clock of the platform, which is 300 MHz on these cards; `v++` lowers it for a circuit that is slower.
`--clock-mhz=150` builds for 150 MHz instead.
A build takes far longer than for the Basys 3: more than an hour for a CPU of five thousand components.

### Cache

A finished build is kept under its build ID, so compiling the same circuit for the same board again goes straight to programming it.
The build ID is a hash of the circuit as the backend lowers it: the nodes with their modules and parameters, their connections and the layout of the state.
A revision number of the backend goes into it too.
It does not cover the RTL, the constraints and scripts of a target, the tools, or the options the backend passes them, so a change to those keeps the finished builds in use.
To build again anyway, delete the directory of the build, or set `MCHPRS_FPGA_CACHE` or `MCHPRS_XRT_DIRECTORY` to another directory.

The revision number is `BUILD_REVISION` in [`design.rs`](../../crates/redpiler_fpga/src/design.rs).
Raise it with a change that builds made before it do not work with: to the requests of the host, to what a node module or the sequencer does, or to how the tick is composed.

| Target | Builds are in |
| --- | --- |
| Basys 3 | `basys3/<part>/<build ID>` of `MCHPRS_FPGA_CACHE`, which defaults to `mchprs-fpga` in `$XDG_CACHE_HOME` or `~/.cache` |
| Alveo | `<platform>/<build ID>` of `MCHPRS_XRT_DIRECTORY`, next to the files Vivado built them from; `--clock-mhz` appends `-<MHz>mhz` |

## Scheduling Semantics

The same as [`phase`](Phase.md#scheduling-semantics): after every redstone tick the circuit has the state that `phase` has.

## Running

A redstone tick takes one clock cycle, at the fastest clock the routed circuit allows.
The nodes are written to run one tick priority per clock cycle.
Yosys exposes the current and next values of each flip-flop once per node module and parameter set.
The build chains these transitions in priority order, optimizes a whole tick for each distinct *template*, and connects an instance of it for each node.
A template is a node module with its parameters, the registers it exposes, the control signals and priority strobes it takes, and the encodings of its inputs. Nodes that agree in all of these share one.
A prioritized repeater with a delay of 1 is *pulse-free* if the compiler proves that it never has to end a pulse on its own. Its tick then copies its rear input, unless it is locked.
The board runs its ticks by itself: at a rate, without a limit, or for a number of ticks.
At a rate, a tick whose time comes while the board is busy starts late, and the board does not catch up.
Inputs and reads take effect between two ticks.

## Passes

The same as [`phase`](Phase.md#passes).

## Flags

| Flag | Short | Description |
| --- | --- | --- |
| `--optimize` | `-o` | Run the passes. Redstone wire is removed unless it is an output or a probe reads it, which makes the circuit smaller. |
| `--io-only` | `-i` | Only inputs, outputs and the components probes read show their state, and the board reads back only these. A reset then returns the plot to its state before compiling, and `/radvance settle` is unavailable. |
| `--wire-dot-out` | `-d` | Treat redstone wire without connections (dots) as outputs. |
| `--wire-cross-out` | `-c` | Treat redstone wire connected on all four sides (crosses) as outputs. |
| `--illegal-states-out` | `-l` | Treat redstone wire connected on exactly one side as outputs. |
| `--basys3` | | Run the circuit on a Digilent Basys 3 board (default). |
| `--port=<path>` | | The serial port of the board, if more than one is attached. |
| `--simulate` | | Run the circuit in Verilator instead of on a board. |
| `--xrt` | | Run the circuit on an Alveo card with an XRT shell. |
| `--platform=<name>` | | The Vitis platform of the card, which `--xrt` needs. |
| `--clock-mhz=<MHz>` | | Build for this kernel clock frequency instead of that of the platform. |
| `--build-host=<host>` | | Run Vivado and v++ on this ssh destination instead of this machine. |
| `--board-host=<host>` | | Use the card of this ssh destination instead of one in this machine. |

## Limits

- `fpga` cannot halt on [breakpoints](../Redpiler.md#breakpoints).
- The board is read at intervals, so a component that changes and changes back between two reads is not shown. A player does not hear an iron trapdoor that opens and closes between two reads.
- A settle can run past the tick at which the circuit settles.
- A counted run is limited to 2^40 - 1 ticks.
- With `--xrt`, the circuit runs on the first card of the board host.
- With `--simulate`, the simulation clocks the circuit only while it answers a request and for a short while after, so a run without a tick count advances only as requests arrive and is slow.

## Tests

[`rilc fuzz diff`](../rilc.md#fuzzing) checks that `fpga` shows what `phase` shows; it needs a rilc built with `--features fpga`.
The circuits in [`crates/redpiler_fpga/tests/circuits`](../../crates/redpiler_fpga/tests/circuits) hold cases that random circuits rarely produce.

```sh
rilc fuzz diff -b phase -b "fpga --simulate" --cases 100
rilc fuzz diff crates/redpiler_fpga/tests/circuits/*.ril -b phase -b "fpga --simulate" --cases 100
rilc fuzz diff crates/redpiler_fpga/tests/circuits/*.ril -b "phase -o -i" -b "fpga --simulate -o -i" --cases 100
```

On a board, leave out `--simulate` and add `--jobs 1`.
`--simulate` runs the circuit as it is before synthesis, so only a run on a board checks what synthesis made of it.
