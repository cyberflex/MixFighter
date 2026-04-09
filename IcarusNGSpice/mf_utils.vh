function integer voltage_to_dac8bit(input real v);
    voltage_to_dac = (v < 0.0) ? 0 : (v > 1.8) ? 255 : (integer)(v/1.8*255 + 0.5);
endfunction