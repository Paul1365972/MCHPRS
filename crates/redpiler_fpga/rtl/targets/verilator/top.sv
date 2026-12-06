module top;
    // IEEE 1800 pre-opened file descriptors.
    localparam int STDIN = 32'h8000_0000;
    localparam int STDOUT = 32'h8000_0001;
    localparam int FREE_RUN_CLOCKS = 4096;

    logic clock = 0;
    logic rx_valid = 0;
    logic [7:0] rx_data = 0;
    logic tx_valid;
    logic [7:0] tx_data;

    logic request_valid;
    logic [63:0] request;
    logic request_ready;
    logic reply_valid;
    logic [31:0] reply;
    logic reply_ready;
    logic paused;
    logic [15:0] ticks_low;
    wire unused = &{1'b0, ticks_low};

    int next_byte;
    int tx_bytes = 0;
    int expected_bytes;
    logic [63:0] raw_request;
    circuit_pkg::request_t parsed_request;

    always #1 clock = ~clock;

    bytes link (
        .clock(clock),
        .rx_valid(rx_valid),
        .rx_data(rx_data),
        .tx_valid(tx_valid),
        .tx_data(tx_data),
        .tx_ready(1'b1),
        .request_valid(request_valid),
        .request(request),
        .request_ready(request_ready),
        .reply_valid(reply_valid),
        .reply(reply),
        .reply_ready(reply_ready)
    );

    circuit circuit (
        .clock(clock),
        .request_valid(request_valid),
        .request(request),
        .request_ready(request_ready),
        .reply_valid(reply_valid),
        .reply(reply),
        .reply_ready(reply_ready),
        .paused(paused),
        .ticks_low(ticks_low)
    );

    always @(posedge clock) begin
        if (tx_valid) begin
            $fwrite(STDOUT, "%c", tx_data);
            tx_bytes++;
        end
    end

    initial begin
        forever begin
            for (int i = 0; i < 8; i++) begin
                next_byte = $fgetc(STDIN);
                if (next_byte < 0) $finish;
                raw_request[i*8 +: 8] = 8'(next_byte);
                @(negedge clock);
                rx_data = 8'(next_byte);
                rx_valid = 1;
                @(negedge clock);
                rx_valid = 0;
            end
            parsed_request = circuit_pkg::request_t'(raw_request);
            unique case (parsed_request.contents)
                circuit_pkg::CONTENTS_SHOWN:
                    expected_bytes = (circuit_pkg::HEADER_WORDS + circuit_pkg::SHOWN_WORDS) * 4;
                circuit_pkg::CONTENTS_ALL:
                    expected_bytes = (circuit_pkg::HEADER_WORDS + circuit_pkg::STATE_WORDS) * 4;
                default:
                    expected_bytes = circuit_pkg::HEADER_WORDS * 4;
            endcase
            wait (tx_bytes >= expected_bytes);
            tx_bytes = 0;
            $fflush(STDOUT);
            for (int clocks = 0; clocks < FREE_RUN_CLOCKS && !paused; clocks++) @(posedge clock);
        end
    end
endmodule
