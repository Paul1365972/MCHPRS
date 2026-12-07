module control (
    input logic clock,
    input logic request_valid,
    input logic [63:0] request,
    output logic request_ready,
    output logic reply_valid,
    output logic [31:0] reply,
    input logic reply_ready,
    output logic [15:0] replied_ticks = 0,

    output logic hold = 0,
    output circuit_pkg::request_t held_request = '0,
    input logic acknowledge,
    input logic [63:0] ticks,
    input logic [circuit_pkg::STATE_BITS-1:0] state
);
    localparam int REPLY_WORDS = circuit_pkg::HEADER_WORDS + circuit_pkg::STATE_WORDS;
    localparam int WORD_INDEX_BITS = $clog2(REPLY_WORDS);
    localparam int READBACK_CLOCKS = 2;

    typedef enum logic [1:0] {
        IDLE,
        HOLDING,
        REPLYING,
        RELEASING
    } step_t;

    step_t step = IDLE;
    (* ASYNC_REG = "TRUE" *) logic [1:0] acknowledge_sync = 0;
    logic [WORD_INDEX_BITS-1:0] word_idx = 0;
    logic [READBACK_CLOCKS-1:0] word_age = 0;

    logic acknowledged;
    logic [REPLY_WORDS*32-1:0] reply_words;
    logic [WORD_INDEX_BITS-1:0] last_word_idx;
    logic reply_taken;

    assign acknowledged = acknowledge_sync[1];
    assign request_ready = step == IDLE;
    assign reply_words = {(circuit_pkg::STATE_WORDS*32)'(state), ticks, circuit_pkg::BUILD_ID};
    assign reply_valid = step == REPLYING && word_age[READBACK_CLOCKS-1];
    assign reply_taken = reply_valid && reply_ready;

    always_comb begin
        unique case (held_request.contents)
            circuit_pkg::CONTENTS_SHOWN:
                last_word_idx = WORD_INDEX_BITS'(circuit_pkg::HEADER_WORDS + circuit_pkg::SHOWN_WORDS - 1);
            circuit_pkg::CONTENTS_ALL:
                last_word_idx = WORD_INDEX_BITS'(circuit_pkg::HEADER_WORDS + circuit_pkg::STATE_WORDS - 1);
            default:
                last_word_idx = WORD_INDEX_BITS'(circuit_pkg::HEADER_WORDS - 1);
        endcase
    end

    readback #(.WORDS(REPLY_WORDS), .INDEX_BITS(WORD_INDEX_BITS)) readback (
        .clock(clock),
        .index(word_idx),
        .words(reply_words),
        .word(reply)
    );

    always_ff @(posedge clock) begin
        acknowledge_sync <= {acknowledge_sync[0], acknowledge};
        hold <= step == HOLDING || step == REPLYING;
        word_age <= step == REPLYING && !reply_taken ? {word_age[READBACK_CLOCKS-2:0], 1'b1} : '0;

        unique case (step)
            IDLE: if (request_valid) begin
                held_request <= circuit_pkg::request_t'(request);
                word_idx <= 0;
                step <= HOLDING;
            end
            HOLDING: if (acknowledged) begin
                replied_ticks <= ticks[15:0];
                step <= REPLYING;
            end
            REPLYING: if (reply_taken) begin
                if (word_idx == last_word_idx) step <= RELEASING;
                else word_idx <= word_idx + 1'b1;
            end
            RELEASING: if (!acknowledged) step <= IDLE;
        endcase
    end

`ifndef SYNTHESIS
    wire circuit_pkg::request_t incoming_request = circuit_pkg::request_t'(request);
    always_ff @(posedge clock) begin
        assert (!(request_valid && request_ready
            && incoming_request.opcode == circuit_pkg::OP_TARGET));
    end
`endif
endmodule
