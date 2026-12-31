`timescale 1ps/1ps


module shift_register_tb;

    reg clk = 0;
    reg reset = 1;
    reg enable = 0;
    reg serial_in = 0;

    wire[3:0] data;
    wire serial_out;


    shift_register dut(
        .clk(clk),
        .reset(reset),
        .enable(enable),
        .serial_in(serial_in),
        .data(data),
    )


    always #5 clk = ~clk;

    task check;
        input rst;
        input en;
        input bit_in;
        input [3:0] expected;


    begin
            @(negedge clk);

            reset = rst;
            enable = en;
            serial_in = bin_in;


            @(posedge clk);
            #1;

            if (data !== expected) begin
                $display(
                    "Fail: expected= %b, actual=%b"
                )