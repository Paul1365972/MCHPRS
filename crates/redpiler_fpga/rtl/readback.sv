module readback #(
    parameter int WORDS = 1,
    parameter int INDEX_BITS = 1
) (
    input logic clock,
    input logic [INDEX_BITS-1:0] index,
    input logic [WORDS*32-1:0] words,
    output logic [31:0] word = 0
);
    localparam int BANK_OFFSET_BITS = 4;
    localparam int BANK_WORDS = 1 << BANK_OFFSET_BITS;
    localparam int BANKS = (WORDS + BANK_WORDS - 1) / BANK_WORDS;

    logic [INDEX_BITS+BANK_OFFSET_BITS-1:0] padded_index;
    logic [BANK_OFFSET_BITS-1:0] offset;
    logic [INDEX_BITS-1:0] bank;
    logic [BANKS*BANK_WORDS*32-1:0] padded_words;
    logic [BANKS*32-1:0] bank_words;

    assign padded_index = (INDEX_BITS + BANK_OFFSET_BITS)'(index);
    assign offset = padded_index[BANK_OFFSET_BITS-1:0];
    assign bank = padded_index[BANK_OFFSET_BITS +: INDEX_BITS];
    assign padded_words = (BANKS * BANK_WORDS * 32)'(words);

    for (genvar b = 0; b < BANKS; b++) begin : banks
        logic [31:0] bank_word = 0;
        assign bank_words[b*32 +: 32] = bank_word;
        always_ff @(posedge clock)
            bank_word <= padded_words[(b * BANK_WORDS + int'(offset)) * 32 +: 32];
    end

    always_ff @(posedge clock)
        word <= bank_words[bank*32 +: 32];
endmodule
