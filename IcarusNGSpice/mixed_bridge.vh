function integer spice_sync(input real v);
`ifdef MIXED_SIM
    $spice_sync();
`endif
endfunction
