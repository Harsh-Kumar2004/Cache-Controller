// ============================================================================
// Module 1: addr_decoder
// Purpose : Purely combinational address splitter. Slices a 32-bit CPU address
//           into tag, set index, word offset, and byte offset.
// Default : Config 1 (1 KB, Direct-Mapped, 16-byte block, 32-bit word)
// ============================================================================
module addr_decoder #(
    parameter ADDR_WIDTH       = 32,
    parameter BYTE_OFFSET_BITS = 2,  // 4 bytes per word (2^2 = 4)
    parameter WORD_OFFSET_BITS = 2,  // 4 words per 16-byte block (2^2 = 4)
    parameter INDEX_BITS       = 6,  // 64 sets (5 for 32 sets, 7 for 128 sets)
    parameter TAG_BITS         = ADDR_WIDTH - INDEX_BITS - WORD_OFFSET_BITS - BYTE_OFFSET_BITS
)(
    input  wire [ADDR_WIDTH-1:0]       cpu_addr,

    output wire [TAG_BITS-1:0]         tag,
    output wire [INDEX_BITS-1:0]       index,
    output wire [WORD_OFFSET_BITS-1:0] word_offset,
    output wire [BYTE_OFFSET_BITS-1:0] byte_offset
);

    // Bit boundary markers make the slices below easy to read and verify
    localparam WORD_OFFSET_LSB = BYTE_OFFSET_BITS;                   // Bit 2
    localparam INDEX_LSB       = WORD_OFFSET_LSB + WORD_OFFSET_BITS; // Bit 4
    localparam TAG_LSB         = INDEX_LSB + INDEX_BITS;             // Bit 10 (Config 1)

    // Wire-only bit slicing (no flip-flops, no combinational delay)
    assign byte_offset = cpu_addr[BYTE_OFFSET_BITS-1 : 0];
    assign word_offset = cpu_addr[INDEX_LSB-1        : WORD_OFFSET_LSB];
    assign index       = cpu_addr[TAG_LSB-1          : INDEX_LSB];
    assign tag         = cpu_addr[ADDR_WIDTH-1       : TAG_LSB];

endmodule