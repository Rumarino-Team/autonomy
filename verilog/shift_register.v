module shift_register (
    input wire clk,
    input wire reset,
    input wire enable,
    input wire serial_in,
    input wire load,
    inputk wire[3:0] parallel_in,
    output reg[3:0] data,
    output wire serial_out
);


    always @(posedge clk) begin
        if(reset) begin
            data <= 4'b0000;
        else if(load) begin
            data <= parallel_in;
        end 
        else if(enable) begin
            // data[3] <= data[2];
            // data[2] <= data[1];
            // data[1] <= data[0];
            // data[0] <= serial_in;
            // another way to express this is:
            data <= {data[2:0], serial_in};
            // Curly braces represent concatenation

        end
        assign serial_out = data[3];    
    end

    
endmodule