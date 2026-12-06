// Countdown bit k runs out on the (k+1)th tick boundary.
// Scheduling on `tick_start` comes from what the previous tick's last priority changed,
// so it enters the top bit before the shift.
// Snapshots read the countdown between ticks.
module timer #(
    parameter int DELAY,
    parameter int PENDING_DELAY,
    parameter int FIRES = circuit_pkg::FIRES_ON_EXPIRY,
    localparam logic [DELAY:0] PENDING_TICK = (DELAY + 1)'(1) << PENDING_DELAY
) (
    input logic clock,
    input logic tick_start,
    input logic schedule,
    // High in the clock of the node's priority; `fire` is high when the node itself fires.
    input logic firing,
    input logic mismatch,
    output logic [DELAY-1:0] countdown = PENDING_TICK[DELAY:1],
    output logic fire,
    output logic pending
);
    // A tick loads both at its start and clears them when the node's priority fires, so
    // `within_tick` lets `tick.rs` keep them as wires.
    (* within_tick *) logic scheduled_for_this_tick = 0;
    (* within_tick *) logic tick_start_mismatch = 0;
    logic [DELAY-1:0] next_countdown;

    always_comb begin
        case (FIRES)
            circuit_pkg::FIRES_IN_PRIORITY: fire = firing;
            circuit_pkg::FIRES_ON_TICK_START_MISMATCH: fire = firing && tick_start_mismatch;
            default: fire = firing && scheduled_for_this_tick;
        endcase
        next_countdown = countdown;
        if (schedule) next_countdown[DELAY-1] = 1'b1;
    end
    assign pending = |countdown || scheduled_for_this_tick;

    always_ff @(posedge clock) begin
        if (tick_start) begin
            countdown <= next_countdown >> 1;
            scheduled_for_this_tick <= next_countdown[0];
            tick_start_mismatch <= mismatch;
        end else begin
            countdown <= next_countdown;
            // A repeater that turns off must not fire again in the priority in which it turns on.
            if (firing) begin
                scheduled_for_this_tick <= 1'b0;
                tick_start_mismatch <= 1'b0;
            end
        end
    end
endmodule
