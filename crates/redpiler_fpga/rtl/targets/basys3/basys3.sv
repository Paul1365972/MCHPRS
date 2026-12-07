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

    logic request_valid;
    logic [63:0] request;
    circuit_pkg::request_t request_fields;
    logic request_ready;
    logic reply_valid;
    logic [31:0] reply;
    logic reply_ready;

    logic for_pll;
    logic pll_request_ready;
    logic pll_reply_valid;
    logic [31:0] pll_reply;
    logic circuit_request_ready;
    logic circuit_reply_valid;
    logic [31:0] circuit_reply;
    logic [15:0] replied_ticks;

    assign request_fields = circuit_pkg::request_t'(request);
    assign for_pll = request_fields.opcode == circuit_pkg::OP_TARGET;
    assign request_ready = for_pll
        ? pll_request_ready
        : (!circuit_clock_enable || circuit_request_ready);

    assign reply_valid = pll_reply_valid || circuit_reply_valid;
    assign reply = pll_reply_valid ? pll_reply : circuit_reply;

    BUFG board_buffer (.I(clock), .O(board_clock));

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
        .request_valid(request_valid),
        .request(request),
        .request_ready(request_ready),
        .reply_valid(reply_valid),
        .reply(reply),
        .reply_ready(reply_ready)
    );

    pll #(
        .OSCILLATOR_HERTZ(board_pkg::OSCILLATOR_HERTZ),
        .MULTIPLIER(board_pkg::PLL_MULTIPLIER),
        .INPUT_DIVIDER(board_pkg::PLL_INPUT_DIVIDER),
        .OUTPUT_DIVIDER(board_pkg::PLL_OUTPUT_DIVIDER)
    ) clock_pll (
        .oscillator(clock),
        .board_clock(board_clock),
        .request_valid(request_valid && for_pll),
        .request_payload(
            board_pkg::pll_payload_t'(request_fields.argument[board_pkg::PLL_PAYLOAD_BITS-1:0])
        ),
        .request_ready(pll_request_ready),
        .reply_valid(pll_reply_valid),
        .reply(pll_reply),
        .reply_ready(reply_ready),
        .clock_enable(circuit_clock_enable),
        .unbuffered(unbuffered_circuit_clock)
    );

    BUFGCE circuit_buffer (
        .I(unbuffered_circuit_clock),
        .CE(circuit_clock_enable),
        .O(circuit_clock)
    );

    circuit circuit (
        .host_clock(board_clock),
        .request_valid(request_valid && !for_pll && circuit_clock_enable),
        .request(request),
        .request_ready(circuit_request_ready),
        .reply_valid(circuit_reply_valid),
        .reply(circuit_reply),
        .reply_ready(reply_ready && !pll_reply_valid),
        .replied_ticks(replied_ticks),
        .circuit_clock(circuit_clock),
        .paused()
    );

    seven_segment display (
        .clock(board_clock),
        .digits(replied_ticks),
        .decimal_point(!circuit_clock_enable),
        .segment_n(segment_n),
        .anode_n(anode_n),
        .decimal_point_n(decimal_point_n)
    );
endmodule
