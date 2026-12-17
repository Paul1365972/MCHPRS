module bytes #(
    parameter int IDLE_CLOCKS = 0
) (
    input logic clock,
    input logic rx_valid,
    input logic [7:0] rx_data,
    output logic tx_valid,
    output logic [7:0] tx_data,
    input logic tx_ready,
    output logic request_valid = 0,
    output logic [63:0] request = 0,
    input logic request_ready,
    input logic reply_valid,
    input logic [31:0] reply,
    output logic reply_ready
);
    localparam int IDLE_BITS = IDLE_CLOCKS > 0 ? $clog2(IDLE_CLOCKS + 1) : 1;

    logic [63:0] rx_shift = 0;
    logic [2:0] rx_count = 0;
    logic [IDLE_BITS-1:0] idle_clocks = 0;
    logic [31:0] tx_shift = 0;
    logic [2:0] tx_left = 0;

    assign reply_ready = tx_left == 0;
    assign tx_valid = tx_left != 0;
    assign tx_data = tx_shift[7:0];

    always_ff @(posedge clock) begin
        if (request_valid && request_ready) request_valid <= 0;

        if (rx_valid) begin
            idle_clocks <= 0;
            if (!request_valid || request_ready) begin
                rx_shift <= {rx_data, rx_shift[63:8]};
                if (rx_count == 3'd7) begin
                    request <= {rx_data, rx_shift[63:8]};
                    request_valid <= 1;
                    rx_count <= 0;
                end else begin
                    rx_count <= rx_count + 1'b1;
                end
            end
        end else if (IDLE_CLOCKS > 0 && rx_count != 0) begin
            if (idle_clocks == IDLE_BITS'(IDLE_CLOCKS - 1)) begin
                rx_count <= 0;
                idle_clocks <= 0;
            end else begin
                idle_clocks <= idle_clocks + 1'b1;
            end
        end

        if (reply_valid && reply_ready) begin
            tx_shift <= reply;
            tx_left <= 3'd4;
        end else if (tx_valid && tx_ready) begin
            tx_shift <= {8'd0, tx_shift[31:8]};
            tx_left <= tx_left - 1'b1;
        end
    end
endmodule
