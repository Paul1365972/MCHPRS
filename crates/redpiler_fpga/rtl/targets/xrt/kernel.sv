// The shell resets only the bus, so the circuit keeps the state its xclbin was loaded with.
module mchprs_kernel (
    input logic ap_clk,
    input logic ap_rst_n,

    input logic s_axi_control_awvalid,
    output logic s_axi_control_awready,
    input logic [11:0] s_axi_control_awaddr,

    input logic s_axi_control_wvalid,
    output logic s_axi_control_wready,
    input logic [31:0] s_axi_control_wdata,
    input logic [3:0] s_axi_control_wstrb,

    output logic s_axi_control_bvalid = 0,
    input logic s_axi_control_bready,
    output logic [1:0] s_axi_control_bresp,

    input logic s_axi_control_arvalid,
    output logic s_axi_control_arready,
    input logic [11:0] s_axi_control_araddr,

    output logic s_axi_control_rvalid = 0,
    input logic s_axi_control_rready,
    output logic [31:0] s_axi_control_rdata = 0,
    output logic [1:0] s_axi_control_rresp
);
    // Writing the high half sends the request; reading a reply word takes it.
    localparam logic [11:0] REQUEST_LOW = 12'h010;
    localparam logic [11:0] REQUEST_HIGH = 12'h014;
    localparam logic [11:0] STATUS = 12'h018;
    localparam logic [11:0] REPLY = 12'h01c;

    logic request_valid = 0;
    logic [63:0] request = 0;
    logic request_ready;
    logic reply_valid;
    logic [31:0] reply;
    logic reply_ready;

    logic write;
    logic read;
    logic idle;

    assign write = s_axi_control_awvalid && s_axi_control_wvalid && !s_axi_control_bvalid;
    assign s_axi_control_awready = write;
    assign s_axi_control_wready = write;
    assign s_axi_control_bresp = 2'b00;

    assign read = s_axi_control_arvalid && !s_axi_control_rvalid;
    assign s_axi_control_arready = read;
    assign s_axi_control_rresp = 2'b00;

    assign idle = request_ready && !request_valid;
    assign reply_ready = read && s_axi_control_araddr == REPLY;

    circuit circuit (
        .host_clock(ap_clk),
        .request_valid(request_valid),
        .request(request),
        .request_ready(request_ready),
        .reply_valid(reply_valid),
        .reply(reply),
        .reply_ready(reply_ready),
        .replied_ticks(),
        .circuit_clock(ap_clk),
        .paused()
    );

    always_ff @(posedge ap_clk) begin
        if (request_ready) request_valid <= 0;
        if (s_axi_control_bready) s_axi_control_bvalid <= 0;
        if (s_axi_control_rready) s_axi_control_rvalid <= 0;

        if (write) begin
            s_axi_control_bvalid <= 1;
            unique case (s_axi_control_awaddr)
                REQUEST_LOW: request[31:0] <= s_axi_control_wdata;
                REQUEST_HIGH: begin
                    request[63:32] <= s_axi_control_wdata;
                    request_valid <= 1;
                end
                default: ;
            endcase
        end

        if (read) begin
            s_axi_control_rvalid <= 1;
            unique case (s_axi_control_araddr)
                STATUS: s_axi_control_rdata <= {30'd0, reply_valid, idle};
                REPLY: s_axi_control_rdata <= reply;
                default: s_axi_control_rdata <= '0;
            endcase
        end

        if (!ap_rst_n) begin
            request_valid <= 0;
            s_axi_control_bvalid <= 0;
            s_axi_control_rvalid <= 0;
        end
    end
endmodule
