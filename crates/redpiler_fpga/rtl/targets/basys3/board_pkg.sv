// serial.rs holds the same baud rate, pll.rs the same oscillator, multiplier and payload layout.
package board_pkg;
    localparam int OSCILLATOR_HERTZ = 100000000;
    localparam int BAUD = 4000000;
    localparam int PLL_MULTIPLIER = 48;
    // The PLL stays in reset until a request sets its dividers, so these only have to be legal.
    localparam int PLL_INPUT_DIVIDER = 3;
    localparam int PLL_OUTPUT_DIVIDER = 16;
    localparam int PLL_PAYLOAD_BITS = 28;

    typedef struct packed {
        logic [1:0] input_flags;
        logic [11:0] input_times;
        logic [1:0] output_flags;
        logic [11:0] output_times;
    } pll_payload_t;
endpackage
