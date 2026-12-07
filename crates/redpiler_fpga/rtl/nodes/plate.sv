// A pressed plate always has a pending tick, so a touch need not ask whether it is pressed.
module plate #(
    parameter int DELAY,
    parameter logic POWERED,
    parameter logic TOUCHED,
    parameter int PENDING_DELAY
) (
    input logic clock,
    input logic tick_start,
    input logic firing,
    input logic selected,
    input circuit_pkg::input_t taken_input,
    output logic powered = POWERED,
    output logic touched = TOUCHED,
    output logic [DELAY-1:0] countdown
);
    logic was_selected = 0;
    logic touched_next;
    logic pressed;
    logic released;
    logic rechecked_touched;
    logic fire;
    logic pending;
    logic schedule;

    always_comb begin
        touched_next = touched;
        if (was_selected)
            touched_next = taken_input.kind == circuit_pkg::INPUT_TOGGLE ? !touched : taken_input.value[0];
    end

    assign pressed = was_selected && touched_next;
    assign released = fire && !touched;
    assign rechecked_touched = fire && powered && touched;
    assign schedule = (pressed && !pending) || rechecked_touched;

    timer #(.DELAY(DELAY), .PENDING_DELAY(PENDING_DELAY)) timer (
        .clock(clock), .tick_start(tick_start), .schedule(schedule), .firing(firing),
        .mismatch(1'b0), .countdown(countdown), .fire(fire), .pending(pending)
    );

    always_ff @(posedge clock) begin
        was_selected <= selected;
        powered <= pressed || (powered && !released);
        touched <= touched_next;
    end
endmodule
