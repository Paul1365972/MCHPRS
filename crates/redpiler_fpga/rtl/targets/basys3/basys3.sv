module basys3 (
    input logic clock,
    input logic serial_receive,
    output logic serial_transmit,
    output logic [6:0] segment_n,
    output logic [3:0] anode_n,
    output logic decimal_point_n
);
    localparam int CLOCKS_PER_BIT = board_pkg::OSCILLATOR_HERTZ / board_pkg::BAUD;
    localparam int UART_IDLE_RESET_CLOCKS = board_pkg::OSCILLATOR_HERTZ / 1000;

    logic board_clock;
    // nextpnr reports fmax under this net name, so BUFGCE sits in the top module.
    logic circuit_clock;
    logic unbuffered_circuit_clock;
    logic circuit_clock_enable;

    logic rx_valid;
    logic [7:0] rx_data;
    logic tx_valid;
    logic [7:0] tx_data;
    logic tx_ready;

    logic board_req_valid;
    logic [63:0] board_req;
    circuit_pkg::request_t board_req_fields;
    logic board_req_ready;
    logic board_rep_valid;
    logic [31:0] board_rep;
    logic board_rep_ready;

    logic is_shell;
    logic pll_req_valid;
    logic pll_req_ready;
    logic pll_rep_valid;
    logic [31:0] pll_rep;

    logic circuit_req_valid_board;
    logic circuit_req_ready_board;
    logic circuit_rep_valid_board;
    logic [31:0] circuit_rep_board;

    logic circuit_req_valid;
    logic [63:0] circuit_req;
    logic circuit_req_ready;
    logic circuit_rep_valid;
    logic [31:0] circuit_rep;
    logic circuit_rep_ready;

    logic paused;
    logic [15:0] ticks_low;
    logic ticks_src_ready;
    logic ticks_dst_valid;
    logic [15:0] display_ticks;
    wire unused = &{1'b0, paused, ticks_src_ready, ticks_dst_valid};

    assign board_req_fields = circuit_pkg::request_t'(board_req);
    assign is_shell = board_req_fields.opcode == circuit_pkg::OP_SHELL;
    assign pll_req_valid = board_req_valid && is_shell;
    assign circuit_req_valid_board = board_req_valid && !is_shell && circuit_clock_enable;
    assign board_req_ready = is_shell
        ? pll_req_ready
        : (circuit_req_ready_board && circuit_clock_enable);

    assign board_rep_valid = pll_rep_valid || circuit_rep_valid_board;
    assign board_rep = pll_rep_valid ? pll_rep : circuit_rep_board;

    BUFG board_buffer (.I(clock), .O(board_clock));

    pll #(
        .OSCILLATOR_HERTZ(board_pkg::OSCILLATOR_HERTZ),
        .MULTIPLIER(board_pkg::PLL_MULTIPLIER),
        .INPUT_DIVIDER(board_pkg::PLL_INPUT_DIVIDER),
        .OUTPUT_DIVIDER(board_pkg::PLL_OUTPUT_DIVIDER)
    ) clock_pll (
        .oscillator(clock),
        .board_clock(board_clock),
        .request_valid(pll_req_valid),
        .request_payload(
            board_pkg::pll_payload_t'(board_req_fields.argument[board_pkg::PLL_PAYLOAD_BITS-1:0])
        ),
        .request_ready(pll_req_ready),
        .reply_valid(pll_rep_valid),
        .reply(pll_rep),
        .reply_ready(board_rep_ready),
        .clock_enable(circuit_clock_enable),
        .unbuffered(unbuffered_circuit_clock)
    );

    BUFGCE circuit_buffer (
        .I(unbuffered_circuit_clock),
        .CE(circuit_clock_enable),
        .O(circuit_clock)
    );

    uart_rx #(.CLOCKS_PER_BIT(CLOCKS_PER_BIT)) receiver (
        .clock(board_clock), .line(serial_receive), .valid(rx_valid), .data(rx_data)
    );
    uart_tx #(.CLOCKS_PER_BIT(CLOCKS_PER_BIT)) transmitter (
        .clock(board_clock), .valid(tx_valid), .data(tx_data), .ready(tx_ready),
        .line(serial_transmit)
    );

    bytes #(.IDLE_CLOCKS(UART_IDLE_RESET_CLOCKS)) link (
        .clock(board_clock),
        .rx_valid(rx_valid),
        .rx_data(rx_data),
        .tx_valid(tx_valid),
        .tx_data(tx_data),
        .tx_ready(tx_ready),
        .request_valid(board_req_valid),
        .request(board_req),
        .request_ready(board_req_ready),
        .reply_valid(board_rep_valid),
        .reply(board_rep),
        .reply_ready(board_rep_ready)
    );

    crossing #(.WIDTH(64)) req_crossing (
        .src_clock(board_clock),
        .src_valid(circuit_req_valid_board),
        .src_data(board_req),
        .src_ready(circuit_req_ready_board),
        .dst_clock(circuit_clock),
        .dst_valid(circuit_req_valid),
        .dst_data(circuit_req),
        .dst_ready(circuit_req_ready)
    );

    crossing #(.WIDTH(32)) rep_crossing (
        .src_clock(circuit_clock),
        .src_valid(circuit_rep_valid),
        .src_data(circuit_rep),
        .src_ready(circuit_rep_ready),
        .dst_clock(board_clock),
        .dst_valid(circuit_rep_valid_board),
        .dst_data(circuit_rep_board),
        .dst_ready(board_rep_ready && !pll_rep_valid)
    );

    circuit circuit (
        .clock(circuit_clock),
        .request_valid(circuit_req_valid),
        .request(circuit_req),
        .request_ready(circuit_req_ready),
        .reply_valid(circuit_rep_valid),
        .reply(circuit_rep),
        .reply_ready(circuit_rep_ready),
        .paused(paused),
        .ticks_low(ticks_low)
    );

    crossing #(.WIDTH(16)) ticks_crossing (
        .src_clock(circuit_clock),
        .src_valid(1'b1),
        .src_data(ticks_low),
        .src_ready(ticks_src_ready),
        .dst_clock(board_clock),
        .dst_valid(ticks_dst_valid),
        .dst_data(display_ticks),
        .dst_ready(1'b1)
    );

    seven_segment display (
        .clock(board_clock),
        .digits(display_ticks),
        .decimal_point(!circuit_clock_enable),
        .segment_n(segment_n),
        .anode_n(anode_n),
        .decimal_point_n(decimal_point_n)
    );
endmodule
