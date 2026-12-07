module pll #(
    parameter int OSCILLATOR_HERTZ,
    parameter int MULTIPLIER,
    parameter int INPUT_DIVIDER,
    parameter int OUTPUT_DIVIDER
) (
    // Unbuffered oscillator pin: nextpnr rejects a BUFG before PLLE2_ADV.
    input logic oscillator,
    input logic board_clock,
    input logic request_valid,
    input board_pkg::pll_payload_t request_payload,
    output logic request_ready,
    output logic reply_valid = 0,
    output logic [31:0] reply,
    input logic reply_ready,
    output logic clock_enable,
    output logic unbuffered
);
    typedef enum logic [2:0] {
        IDLE,
        READ_REQ,
        READ_WAIT,
        WRITE_WAIT,
        WAIT_LOCK,
        SEND_REPLY
    } step_t;

    step_t step = IDLE;
    logic [1:0] reg_idx = 0;
    board_pkg::pll_payload_t payload = '0;
    logic reset = 1;
    logic den = 0;
    logic dwe = 0;
    logic [6:0] daddr = 0;
    logic [15:0] di = 0;
    logic [15:0] do_data;
    logic drdy;
    logic locked;
    logic feedback;
    (* ASYNC_REG = "TRUE" *) logic [1:0] locked_sync = 0;

    logic [6:0] cur_addr;
    logic [15:0] cur_kept;
    logic [15:0] cur_val;

    // XAPP888 v1.8 Table 15: CLKOUT0 (0x08, 0x09) and DIVCLK (0x16) DRP registers and reserved masks.
    always_comb begin
        unique case (reg_idx)
            2'd0: begin
                cur_addr = 7'h08;
                cur_kept = 16'h1000;
                cur_val = {4'd0, payload.output_times};
            end
            2'd1: begin
                cur_addr = 7'h09;
                cur_kept = 16'hfc00;
                cur_val = {8'd0, payload.output_flags, 6'd0};
            end
            default: begin
                cur_addr = 7'h16;
                cur_kept = 16'hc000;
                cur_val = {2'd0, payload.input_flags, payload.input_times};
            end
        endcase
    end

    assign request_ready = step == IDLE;
    assign reply = circuit_pkg::BUILD_ID;
    assign clock_enable = !reset && locked_sync[1];

    PLLE2_ADV #(
        .CLKIN1_PERIOD(1.0e9 / OSCILLATOR_HERTZ),
        .CLKFBOUT_MULT(MULTIPLIER),
        .DIVCLK_DIVIDE(INPUT_DIVIDER),
        .CLKOUT0_DIVIDE(OUTPUT_DIVIDER)
    ) pll_inst (
        .CLKIN1(oscillator), .CLKIN2(1'b0), .CLKINSEL(1'b1),
        .CLKFBIN(feedback), .CLKFBOUT(feedback), .CLKOUT0(unbuffered),
        .RST(reset), .PWRDWN(1'b0), .LOCKED(locked),
        .DCLK(board_clock), .DEN(den), .DWE(dwe), .DADDR(daddr),
        .DI(di), .DO(do_data), .DRDY(drdy)
    );

    always_ff @(posedge board_clock) begin
        locked_sync <= {locked_sync[0], locked};
        den <= 0;

        unique case (step)
            IDLE: if (request_valid) begin
                if (reset) begin
                    payload <= request_payload;
                    reg_idx <= 0;
                    step <= READ_REQ;
                end else begin
                    step <= WAIT_LOCK;
                end
            end
            READ_REQ: begin
                daddr <= cur_addr;
                dwe <= 0;
                den <= 1;
                step <= READ_WAIT;
            end
            READ_WAIT: if (drdy) begin
                di <= (do_data & cur_kept) | cur_val;
                daddr <= cur_addr;
                dwe <= 1;
                den <= 1;
                step <= WRITE_WAIT;
            end
            WRITE_WAIT: if (drdy) begin
                if (reg_idx == 2'd2) begin
                    reset <= 0;
                    step <= WAIT_LOCK;
                end else begin
                    reg_idx <= reg_idx + 1'b1;
                    step <= READ_REQ;
                end
            end
            WAIT_LOCK: if (locked_sync[1]) begin
                reply_valid <= 1;
                step <= SEND_REPLY;
            end
            SEND_REPLY: if (reply_ready) begin
                reply_valid <= 0;
                step <= IDLE;
            end
            default: step <= IDLE;
        endcase
    end
endmodule
