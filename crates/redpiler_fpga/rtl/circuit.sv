// Two levels cross between the host clock and the circuit clock, each through two flip-flops:
// `hold` and `acknowledge`. Everything else crosses as it is and has to hold still:
// the request from before `hold` rises until `acknowledge` has fallen,
// the tick count and the state from before `acknowledge` rises until `hold` has fallen.
module circuit (
    input logic host_clock,
    input logic request_valid,
    input logic [63:0] request,
    output logic request_ready,
    output logic reply_valid,
    output logic [31:0] reply,
    input logic reply_ready,
    output logic [15:0] replied_ticks,

    input logic circuit_clock,
    output logic paused
);
    logic hold;
    circuit_pkg::request_t held_request;
    logic acknowledge;
    logic [63:0] ticks;
    logic [circuit_pkg::STATE_BITS-1:0] state;

    logic ticking;
    logic taken_valid;
    logic [circuit_pkg::NODE_BITS-1:0] taken_node;
    circuit_pkg::input_t taken_input;
    logic shown_read;

    control control (
        .clock(host_clock),
        .request_valid(request_valid),
        .request(request),
        .request_ready(request_ready),
        .reply_valid(reply_valid),
        .reply(reply),
        .reply_ready(reply_ready),
        .replied_ticks(replied_ticks),
        .hold(hold),
        .held_request(held_request),
        .acknowledge(acknowledge),
        .ticks(ticks),
        .state(state)
    );

    sequencer sequencer (
        .clock(circuit_clock),
        .hold(hold),
        .held_request(held_request),
        .acknowledge(acknowledge),
        .ticks(ticks),
        .paused(paused),
        .ticking(ticking),
        .taken_valid(taken_valid),
        .taken_node(taken_node),
        .taken_input(taken_input),
        .shown_read(shown_read)
    );

    tick tick (
        .clock(circuit_clock),
        .run(ticking),
        .taken_valid(taken_valid),
        .taken_node(taken_node),
        .taken_input(taken_input),
        .shown_read(shown_read),
        .state(state)
    );
endmodule
