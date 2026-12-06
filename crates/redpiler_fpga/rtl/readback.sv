module readback #(
    parameter int INDEX_BITS = 1
) (
    input logic clock,
    input logic [INDEX_BITS-1:0] index,
    input logic [circuit_pkg::STATE_BITS-1:0] state,
    output logic [31:0] word = 0
);
    localparam int BANK_OFFSET_BITS = 4;
    localparam int BANK_WORDS = 1 << BANK_OFFSET_BITS;
    localparam int BANKS = (circuit_pkg::STATE_WORDS + BANK_WORDS - 1) / BANK_WORDS;

    logic [INDEX_BITS+BANK_OFFSET_BITS-1:0] padded_index;
    logic [BANK_OFFSET_BITS-1:0] offset;
    logic [INDEX_BITS-1:0] bank;
    logic [BANKS*BANK_WORDS*32-1:0] padded_state;
    logic [BANKS*32-1:0] bank_words;

    assign padded_index = (INDEX_BITS + BANK_OFFSET_BITS)'(index);
    assign offset = padded_index[BANK_OFFSET_BITS-1:0];
    assign bank = padded_index[BANK_OFFSET_BITS +: INDEX_BITS];
    assign padded_state = (BANKS * BANK_WORDS * 32)'(state);

    for (genvar b = 0; b < BANKS; b++) begin : banks
        logic [31:0] bank_word = 0;
        assign bank_words[b*32 +: 32] = bank_word;
        always_ff @(posedge clock)
            bank_word <= padded_state[(b * BANK_WORDS + int'(offset)) * 32 +: 32];
    end

    always_ff @(posedge clock)
        word <= bank_words[bank*32 +: 32];
endmodule
