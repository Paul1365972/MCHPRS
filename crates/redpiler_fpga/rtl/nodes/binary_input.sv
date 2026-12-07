module binary_input #(
    parameter logic POWERED
) (
    input logic clock,
    input logic selected,
    input circuit_pkg::input_t taken_input,
    output logic powered = POWERED
);
    logic was_selected = 0;

    always_ff @(posedge clock) begin
        was_selected <= selected;
        if (was_selected) begin
            if (taken_input.kind == circuit_pkg::INPUT_TOGGLE) powered <= !powered;
            else powered <= taken_input.value[0];
        end
    end
endmodule
