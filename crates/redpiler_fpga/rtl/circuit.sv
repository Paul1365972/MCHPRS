module circuit (
    input logic clock,
    // No tick begins while `hold` is high.
    input logic hold,
    // `run_start` and `input_valid` are high for one clock,
    // one at a time and only while `hold` and `idle` are high.
    input logic run_start,
    // `run_mode`, `run_count`, `input_node` and `input_action` come from the board clock:
    // the circuit reads each in the clock of its strobe alone.
    input pkg::mode_t run_mode,
    input logic [pkg::COUNT_BITS-1:0] run_count,
    // Low from the clock after `input_valid` until the input has settled,
    // and while a tick runs or settles.
    output logic idle,
    output logic [63:0] tick_count,
    output logic paused,
    input logic input_valid,
    input logic [pkg::NODE_BITS-1:0] input_node,
    input pkg::input_t input_action,
    // The shown bits have been read: what marks events since the last read starts over in this clock.
    input logic shown_read,
    // Read while `hold` and `idle` are high, when it and `tick_count` hold still.
    // Its lowest `circuit_pkg::SHOWN_BITS` bits are the shown bits.
    output logic [circuit_pkg::STATE_BITS-1:0] state
);
    logic ticking;
    logic taken_valid;
    logic [pkg::NODE_BITS-1:0] taken_node;
    pkg::input_t taken_input;

    sequencer sequencer (
        .clock(clock), .hold(hold), .run_start(run_start), .run_mode(run_mode),
        .run_count(run_count), .input_valid(input_valid), .input_node(input_node),
        .input_action(input_action), .idle(idle), .ticks(tick_count), .paused(paused),
        .ticking(ticking), .taken_valid(taken_valid), .taken_node(taken_node),
        .taken_input(taken_input)
    );
    // A tick ignores `taken_valid` and `shown_read`: each follows a clock with `hold` high, in
    // which no tick begins.
    tick tick (
        .clock(clock), .run(ticking), .taken_valid(taken_valid), .taken_node(taken_node),
        .taken_input(taken_input), .shown_read(shown_read), .state(state)
    );
endmodule
