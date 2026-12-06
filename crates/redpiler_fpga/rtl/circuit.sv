module circuit (
    input logic clock,
    input logic request_valid,
    input logic [63:0] request,
    output logic request_ready,
    output logic reply_valid,
    output logic [31:0] reply,
    input logic reply_ready,
    output logic paused,
    output logic [15:0] ticks_low
);
    localparam int READBACK_LATENCY = 2;
    localparam int MAX_REPLY_WORDS = circuit_pkg::HEADER_WORDS + circuit_pkg::STATE_WORDS;
    localparam int WORD_INDEX_BITS = $clog2(MAX_REPLY_WORDS + 1);

    typedef enum logic [1:0] {
        IDLE,
        DRAIN,
        WAIT_DRIVE,
        SEND
    } step_t;

    step_t step = IDLE;
    circuit_pkg::request_t req = '0;
    logic [WORD_INDEX_BITS-1:0] word_idx = 0;
    logic [READBACK_LATENCY-1:0] read_age = 0;

    circuit_pkg::mode_t mode = circuit_pkg::MODE_PAUSED;
    logic [circuit_pkg::COUNT_BITS-1:0] remaining = 0;
    logic [circuit_pkg::COUNT_BITS-1:0] period = 0;
    logic ready = 0;
    logic ticking = 0;
    logic [63:0] ticks = 0;
    logic taken_valid = 0;
    logic [circuit_pkg::NODE_BITS-1:0] taken_node = 0;
    circuit_pkg::input_t taken_input = 0;
    logic applying = 0;
    logic settling = 0;

    logic [circuit_pkg::STATE_BITS-1:0] state;
    logic [31:0] readback_word;

    logic hold;
    logic idle;
    logic beginning;
    logic run_start;
    logic input_valid;
    logic shown_read;
    logic [WORD_INDEX_BITS-1:0] total_words;
    logic [WORD_INDEX_BITS-1:0] state_word_idx;

    assign hold = step != IDLE;
    assign idle = !ticking && !taken_valid && !applying && !settling;
    assign paused = mode == circuit_pkg::MODE_PAUSED;
    assign beginning = !hold && ready;
    assign ticks_low = ticks[15:0];

    assign request_ready = step == IDLE;
    assign run_start = step == DRAIN && idle && req.opcode == circuit_pkg::OP_RUN;
    assign input_valid = step == DRAIN && idle && req.opcode == circuit_pkg::OP_APPLY_INPUT;

    always_comb begin
        unique case (req.contents)
            circuit_pkg::CONTENTS_NONE:
                total_words = WORD_INDEX_BITS'(circuit_pkg::HEADER_WORDS);
            circuit_pkg::CONTENTS_SHOWN:
                total_words = WORD_INDEX_BITS'(circuit_pkg::HEADER_WORDS + circuit_pkg::SHOWN_WORDS);
            circuit_pkg::CONTENTS_ALL:
                total_words = WORD_INDEX_BITS'(circuit_pkg::HEADER_WORDS + circuit_pkg::STATE_WORDS);
            default:
                total_words = WORD_INDEX_BITS'(circuit_pkg::HEADER_WORDS);
        endcase
    end

    assign state_word_idx = word_idx >= WORD_INDEX_BITS'(circuit_pkg::HEADER_WORDS)
        ? word_idx - WORD_INDEX_BITS'(circuit_pkg::HEADER_WORDS)
        : '0;

    assign reply_valid = step == SEND
        && (word_idx < WORD_INDEX_BITS'(circuit_pkg::HEADER_WORDS)
            || read_age[READBACK_LATENCY-1]);
    always_comb begin
        unique case (word_idx)
            WORD_INDEX_BITS'(0): reply = circuit_pkg::BUILD_ID;
            WORD_INDEX_BITS'(1): reply = ticks[31:0];
            WORD_INDEX_BITS'(2): reply = ticks[63:32];
            default: reply = readback_word;
        endcase
    end

    assign shown_read = step == SEND
        && reply_valid
        && reply_ready
        && word_idx + 1'b1 == total_words
        && req.contents != circuit_pkg::CONTENTS_NONE;

    tick tick (
        .clock(clock),
        .run(ticking),
        .taken_valid(taken_valid),
        .taken_node(taken_node),
        .taken_input(taken_input),
        .shown_read(shown_read),
        .state(state)
    );

    readback #(.INDEX_BITS(WORD_INDEX_BITS)) readback (
        .clock(clock),
        .index(state_word_idx),
        .state(state),
        .word(readback_word)
    );

    always_ff @(posedge clock) begin
        ticking <= beginning;
        if (ticking) ticks <= ticks + 1'b1;

        unique case (mode)
            circuit_pkg::MODE_PAUSED: ready <= 0;
            circuit_pkg::MODE_UNLIMITED: ready <= 1;
            circuit_pkg::MODE_COUNTED: begin
                ready <= beginning ? remaining > 1 : remaining != 0;
                if (beginning) remaining <= remaining - 1'b1;
                if (remaining == 0) mode <= circuit_pkg::MODE_PAUSED;
            end
            circuit_pkg::MODE_PERIODIC: begin
                if (remaining == 1) begin
                    ready <= 1;
                    remaining <= period;
                end else begin
                    if (beginning) ready <= 0;
                    remaining <= remaining - 1'b1;
                end
            end
        endcase
        if (run_start) begin
            mode <= req.mode;
            remaining <= req.argument[circuit_pkg::COUNT_BITS-1:0];
            period <= req.argument[circuit_pkg::COUNT_BITS-1:0];
            ready <= 0;
        end

        taken_valid <= input_valid;
        if (input_valid) begin
            taken_node <= req.argument[circuit_pkg::NODE_BITS-1:0];
            taken_input <= {req.input_kind, req.input_value};
        end
        applying <= taken_valid;
        settling <= ticking || applying;

        unique case (step)
            IDLE: if (request_valid) begin
                req <= circuit_pkg::request_t'(request);
                step <= DRAIN;
            end
            DRAIN, WAIT_DRIVE: if (idle) begin
                if (step == DRAIN && req.opcode == circuit_pkg::OP_APPLY_INPUT) begin
                    step <= WAIT_DRIVE;
                end else begin
                    word_idx <= 0;
                    read_age <= 0;
                    step <= SEND;
                end
            end
            SEND: begin
                if (reply_valid && reply_ready) begin
                    read_age <= 0;
                    if (word_idx + 1'b1 == total_words) step <= IDLE;
                    else word_idx <= word_idx + 1'b1;
                end else if (word_idx >= WORD_INDEX_BITS'(circuit_pkg::HEADER_WORDS)) begin
                    read_age <= {read_age[READBACK_LATENCY-2:0], 1'b1};
                end
            end
        endcase
    end

`ifndef SYNTHESIS
    wire circuit_pkg::request_t incoming_req = circuit_pkg::request_t'(request);
    always_ff @(posedge clock) begin
        assert (!(ticking && taken_valid));
        assert (!(ticking && shown_read));
        assert (!(run_start && input_valid));
        assert (!(request_valid && request_ready && incoming_req.opcode == circuit_pkg::OP_SHELL));
    end
`endif
endmodule
