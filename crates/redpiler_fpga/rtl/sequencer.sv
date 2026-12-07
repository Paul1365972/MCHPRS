module sequencer (
    input logic clock,
    input logic hold,
    input circuit_pkg::request_t held_request,
    output logic acknowledge = 0,
    output logic [63:0] ticks,
    output logic paused,
    output logic ticking = 0,
    output logic taken_valid = 0,
    output logic [circuit_pkg::NODE_BITS-1:0] taken_node = 0,
    output circuit_pkg::input_t taken_input = 0,
    output logic shown_read
);
    // A carry chain over all bits of a counter is the longest path of the circuit clock outside
    // the tick, so each counter carries from its low to its high bits through a register.
    localparam int TICKS_LOW_BITS = 32;
    localparam int COUNT_LOW_BITS = circuit_pkg::COUNT_BITS / 2;
    localparam int COUNT_HIGH_BITS = circuit_pkg::COUNT_BITS - COUNT_LOW_BITS;

    (* ASYNC_REG = "TRUE" *) logic [1:0] hold_sync = 0;
    logic apply = 0;
    logic applied = 0;

    circuit_pkg::mode_t mode = circuit_pkg::MODE_PAUSED;
    logic [COUNT_LOW_BITS-1:0] remaining_low = 0;
    logic remaining_borrow = 0;
    logic [COUNT_HIGH_BITS-1:0] remaining_high = 0;
    logic [circuit_pkg::COUNT_BITS-1:0] period_start = 0;
    logic period_over = 0;
    logic ready = 0;
    logic applying = 0;
    logic settling = 0;
    logic [TICKS_LOW_BITS-1:0] ticks_low = 0;
    logic ticks_carry = 0;
    logic [63-TICKS_LOW_BITS:0] ticks_high = 0;

    logic held;
    logic idle;
    logic let_go;
    logic run_start;
    logic input_valid;
    logic beginning;
    logic counting;
    logic [COUNT_LOW_BITS-1:0] low_less;
    logic low_borrow;
    logic [COUNT_HIGH_BITS-1:0] high_less;
    logic high_borrow;
    logic none_remaining;

    assign held = hold_sync[1];
    assign idle = !ticking && !apply && !taken_valid && !applying && !settling;
    assign let_go = !held && applied;
    assign run_start = apply && held_request.opcode == circuit_pkg::OP_RUN;
    assign input_valid = apply && held_request.opcode == circuit_pkg::OP_APPLY_INPUT;
    assign shown_read = let_go && held_request.contents != circuit_pkg::CONTENTS_NONE;
    assign beginning = !held && ready;
    assign counting = mode == circuit_pkg::MODE_PERIODIC
        || (mode == circuit_pkg::MODE_COUNTED && (!ready || beginning));

    // In the clock after `remaining_low` wraps, `remaining_high` is one too high.
    // `remaining_low` is not 0 then, so `none_remaining` holds in every clock.
    assign {low_borrow, low_less} = {1'b0, remaining_low} - 1'b1;
    assign {high_borrow, high_less} = {1'b0, remaining_high} - 1'b1;
    assign none_remaining = low_borrow && high_borrow;

    assign ticks = {ticks_high, ticks_low};
    assign paused = mode == circuit_pkg::MODE_PAUSED;

    always_ff @(posedge clock) begin
        hold_sync <= {hold_sync[0], hold};
        apply <= held && idle && !applied;
        applied <= held && (applied || idle);
        acknowledge <= held && applied && idle;

        ticking <= beginning;
        ticks_carry <= 0;
        if (ticking) {ticks_carry, ticks_low} <= {1'b0, ticks_low} + 1'b1;
        if (ticks_carry) ticks_high <= ticks_high + 1'b1;

        if (counting) remaining_low <= low_less;
        remaining_borrow <= counting && low_borrow;
        if (remaining_borrow) remaining_high <= high_less;
        if (period_over) {remaining_high, remaining_low} <= period_start;
        unique case (mode)
            circuit_pkg::MODE_PAUSED: ready <= 0;
            circuit_pkg::MODE_UNLIMITED: ready <= 1;
            circuit_pkg::MODE_COUNTED: if (counting) begin
                ready <= !none_remaining;
                if (none_remaining) mode <= circuit_pkg::MODE_PAUSED;
            end
            circuit_pkg::MODE_PERIODIC: begin
                if (none_remaining) ready <= 1;
                else if (beginning) ready <= 0;
                period_over <= none_remaining;
            end
        endcase
        if (run_start) begin
            mode <= held_request.mode;
            {remaining_high, remaining_low} <= held_request.argument[circuit_pkg::COUNT_BITS-1:0];
            remaining_borrow <= 0;
            period_start <= held_request.argument[circuit_pkg::COUNT_BITS-1:0];
            period_over <= 0;
            ready <= 0;
        end

        taken_valid <= input_valid;
        if (input_valid) begin
            taken_node <= held_request.argument[circuit_pkg::NODE_BITS-1:0];
            taken_input <= {held_request.input_kind, held_request.input_value};
        end
        applying <= taken_valid;
        settling <= ticking || applying;
    end

`ifndef SYNTHESIS
    always_ff @(posedge clock) begin
        assert (!(ticking && taken_valid));
        assert (!(ticking && shown_read));
        assert (!(acknowledge && (!idle || ticks_carry)));
    end
`endif
endmodule
