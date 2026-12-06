package pkg;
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
