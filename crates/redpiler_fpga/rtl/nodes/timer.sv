// Countdown bit k runs out on the (k+1)th tick boundary.
// Scheduling on `tick_start` comes from the previous tick's last phase,
// so it enters the top bit before the shift.
// Snapshots read the countdown between ticks.
module timer #(
    parameter int DELAY,
    parameter int PENDING_DELAY,
    localparam logic [DELAY:0] PENDING_TICK = (DELAY + 1)'(1) << PENDING_DELAY
) (
    input logic clock,
    input logic tick_start,
    input logic schedule,
    // High in the clock of the node's priority; `fire` is high when the node itself fires.
    input logic firing,
    output logic [DELAY-1:0] countdown = PENDING_TICK[DELAY:1],
    output logic fire,
    output logic pending
);
    logic scheduled_for_this_tick = 0;
    logic [DELAY-1:0] next_countdown;

    assign fire = firing && scheduled_for_this_tick;
    assign pending = |countdown || scheduled_for_this_tick;

    always_comb begin
        next_countdown = countdown;
        if (schedule) next_countdown[DELAY-1] = 1'b1;
    end

    always_ff @(posedge clock) begin
        if (tick_start) begin
            countdown <= next_countdown >> 1;
            scheduled_for_this_tick <= next_countdown[0];
        end else begin
            countdown <= next_countdown;
            // Keeping `scheduled_for_this_tick` in the condition avoids a shared control set across distant nodes.
            if (firing && scheduled_for_this_tick) scheduled_for_this_tick <= 1'b0;
        end
    end
endmodule
