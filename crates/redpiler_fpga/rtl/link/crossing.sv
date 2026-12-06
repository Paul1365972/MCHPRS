module crossing #(
    parameter int WIDTH = 32
) (
    input logic src_clock,
    input logic src_valid,
    input logic [WIDTH-1:0] src_data,
    output logic src_ready,
    input logic dst_clock,
    output logic dst_valid = 0,
    output logic [WIDTH-1:0] dst_data = 0,
    input logic dst_ready
);
    logic req = 0;
    logic [WIDTH-1:0] held = 0;
    (* ASYNC_REG = "TRUE" *) logic [1:0] ack_sync = 0;

    // Third stage adds one destination clock of setup margin for held -> dst_data.
    (* ASYNC_REG = "TRUE" *) logic [2:0] req_sync = 0;
    logic ack = 0;

    assign src_ready = req == ack_sync[1];

    always_ff @(posedge src_clock) begin
        ack_sync <= {ack_sync[0], ack};
        if (src_valid && src_ready) begin
            held <= src_data;
            req <= ~req;
        end
    end

    always_ff @(posedge dst_clock) begin
        req_sync <= {req_sync[1:0], req};
        if (dst_valid && dst_ready) dst_valid <= 0;
        if (req_sync[2] != ack && (!dst_valid || dst_ready)) begin
            dst_data <= held;
            dst_valid <= 1;
            ack <= req_sync[2];
        end
    end
endmodule
