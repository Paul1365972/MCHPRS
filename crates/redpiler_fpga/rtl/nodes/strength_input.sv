module strength_input #(
    parameter logic [3:0] STRENGTH
) (
    input logic clock,
    input logic selected,
    input circuit_pkg::input_t taken_input,
    output logic [3:0] strength = STRENGTH
);
    logic was_selected = 0;

    always_ff @(posedge clock) begin
        was_selected <= selected;
        if (was_selected && taken_input.kind == circuit_pkg::INPUT_SET) strength <= taken_input.value;
    end
endmodule
