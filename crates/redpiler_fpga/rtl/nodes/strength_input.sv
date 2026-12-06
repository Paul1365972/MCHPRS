module strength_input #(
    parameter logic [circuit_pkg::NODE_BITS-1:0] INDEX,
    parameter logic [3:0] STRENGTH
) (
    input logic clock,
    input logic taken_valid,
    input logic [circuit_pkg::NODE_BITS-1:0] taken_node,
    input circuit_pkg::input_t taken_input,
    output logic [3:0] strength = STRENGTH
);
    logic was_selected = 0;

    always_ff @(posedge clock) begin
        was_selected <= taken_valid && taken_node == INDEX;
        if (was_selected && taken_input.kind == circuit_pkg::INPUT_SET) strength <= taken_input.value;
    end
endmodule
