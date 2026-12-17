package pkg;
    // protocol.rs encodes requests with these numbers and this field order.
    localparam int COUNT_BITS = 40;
    localparam int ARGUMENT_BITS = 52;
    localparam int HEADER_WORDS = 3;

    typedef enum logic [1:0] {
        OP_READ = 2'd0,
        OP_RUN = 2'd1,
        OP_APPLY_INPUT = 2'd2,
        OP_TARGET = 2'd3
    } opcode_t;

    typedef enum logic [1:0] {
        CONTENTS_NONE = 2'd0,
        CONTENTS_SHOWN = 2'd1,
        CONTENTS_ALL = 2'd2
    } contents_t;

    typedef enum logic [1:0] {
        MODE_PAUSED = 2'd0,
        MODE_UNLIMITED = 2'd1,
        MODE_COUNTED = 2'd2,
        MODE_PERIODIC = 2'd3
    } mode_t;

    typedef enum logic [1:0] {
        INPUT_SET = 2'd0,
        INPUT_TOGGLE = 2'd1,
        INPUT_PRESS = 2'd2,
        INPUT_TOUCH = 2'd3
    } input_kind_t;

    typedef struct packed {
        input_kind_t kind;
        logic [3:0] value;
    } input_t;

    typedef struct packed {
        logic [ARGUMENT_BITS-1:0] argument;
        logic [3:0] input_value;
        input_kind_t input_kind;
        mode_t mode;
        contents_t contents;
        opcode_t opcode;
    } request_t;

    // analysis.rs chooses one of these for the FIRES parameter of a node.
    localparam int FIRES_ON_EXPIRY = 0;
    localparam int FIRES_IN_PRIORITY = 1;
    localparam int FIRES_ON_TICK_START_MISMATCH = 2;

    function automatic logic [3:0] attenuated(logic [3:0] strength, logic [3:0] weight);
        attenuated = strength > weight ? strength - weight : '0;
    endfunction

    function automatic logic [3:0] maximum(logic [3:0] first, logic [3:0] second);
        maximum = first > second ? first : second;
    endfunction

    function automatic logic [3:0] comparator_rear(
        logic far_valid, logic [3:0] far, logic [3:0] default_strength
    );
        comparator_rear = far_valid && default_strength != 4'd15 ? far : default_strength;
    endfunction

    function automatic logic [3:0] comparator_output(
        logic subtract, logic [3:0] rear, logic [3:0] side_strength
    );
        if (rear < side_strength) comparator_output = '0;
        else comparator_output = subtract ? rear - side_strength : rear;
    endfunction

    function automatic logic repeater_ticked(logic powered, logic default_on);
        repeater_ticked = !powered || default_on;
    endfunction

    function automatic logic repeater_pulses(logic powered, logic default_on);
        repeater_pulses = !powered && !default_on;
    endfunction
endpackage
