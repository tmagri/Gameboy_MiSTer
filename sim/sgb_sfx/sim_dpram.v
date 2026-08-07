// sim_dpram.v -- simulation stand-in for rtl/dpram.vhd (VHDL, not readable by
// iverilog). Same interface as the MiSTer dual-port ram template: registered
// reads, synchronous writes on each port.

module dpram #(
    parameter ADDR_WIDTH = 8,
    parameter DATA_WIDTH = 8
)(
    input                    clock_a,
    input  [ADDR_WIDTH-1:0]  address_a,
    input                    wren_a,
    input  [DATA_WIDTH-1:0]  data_a,
    output [DATA_WIDTH-1:0]  q_a,

    input                    clock_b,
    input  [ADDR_WIDTH-1:0]  address_b,
    input                    wren_b,
    input  [DATA_WIDTH-1:0]  data_b,
    output [DATA_WIDTH-1:0]  q_b
);

reg [DATA_WIDTH-1:0] mem [0:(1<<ADDR_WIDTH)-1];

// matches rtl/dpram.vhd's altsyncram: address registered on the port clock,
// output UNREGISTERED (combinational read of the registered address)
reg [ADDR_WIDTH-1:0] addr_a_r, addr_b_r;

always @(posedge clock_a) begin
    if (wren_a) mem[address_a] <= data_a;
    addr_a_r <= address_a;
end

always @(posedge clock_b) begin
    if (wren_b) mem[address_b] <= data_b;
    addr_b_r <= address_b;
end

assign q_a = mem[addr_a_r];
assign q_b = mem[addr_b_r];

endmodule
