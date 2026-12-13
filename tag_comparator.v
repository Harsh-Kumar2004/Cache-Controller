// ============================================================================
// Module 3: tag_comparator
// Purpose : Purely combinational hit checker. Compares the CPU's tag against
//           every way's stored tag in parallel and checks the Valid bit.
// Default : Config 1 (1-way, 22-bit tag). Scales automatically to 2-way.
// ============================================================================
module tag_comparator #(
    parameter NUM_WAYS     = 1,  // 1 for Direct-Mapped, 2 for 2-Way
    parameter TAG_BITS     = 22, // 22 (Config 1 & 4), 23 (Config 2), 21 (Config 3)
    // parameter WAY_IDX_BITS = 1   // Kept at least 1 bit wide so Verilog ports stay legal
)(
    input  wire [TAG_BITS-1:0]          cpu_tag,     // Tag from addr_decoder (latched)
    input  wire [NUM_WAYS*TAG_BITS-1:0] tag_rdata,   // Stored tags from sram_subsystem
    input  wire [NUM_WAYS-1:0]          valid_rdata, // Valid bits from sram_subsystem

    output wire [NUM_WAYS-1:0]          way_hit,     // 1-bit hit flag for each way
    output wire                         cache_hit,   // 1 if ANY way got a hit, else 0
    // output reg  [WAY_IDX_BITS-1:0]      hit_way      // Index number of the winning way (0 or 1)
);

    // ------------------------------------------------------------------------
    // 1. Check each way in parallel
    //    For Config 1 (NUM_WAYS = 1): builds 1 comparator.
    //    For Config 2 (NUM_WAYS = 2): builds 2 comparators side by side.
    // ------------------------------------------------------------------------
    genvar w;
    generate
        for (w = 0; w < NUM_WAYS; w = w + 1) begin : gen_cmp
            // Pick out the TAG_BITS slice belonging to way 'w'
            wire [TAG_BITS-1:0] way_tag;
            assign way_tag = tag_rdata[w*TAG_BITS +: TAG_BITS];

            // A hit requires BOTH: line is valid AND tags are equal
            assign way_hit[w] = valid_rdata[w] && (way_tag == cpu_tag);
        end
    endgenerate

    // ------------------------------------------------------------------------
    // 2. Overall hit flag: OR all way_hit bits together
    //    If any bit in way_hit is 1, cache_hit becomes 1.
    // ------------------------------------------------------------------------
    assign cache_hit = |way_hit;

    // ------------------------------------------------------------------------
    // 3. Convert one-hot way_hit into a binary way number (hit_way)
    //    In 1-way mode, this always outputs 0.
    //    In 2-way mode, outputs 0 if Way 0 hit, or 1 if Way 1 hit.
    // ------------------------------------------------------------------------
    // integer i;
    // always @(*) begin
    //     hit_way = {WAY_IDX_BITS{1'b0}}; // Default to Way 0 (prevents latches)
    //     for (i = 0; i < NUM_WAYS; i = i + 1) begin
    //         if (way_hit[i]) begin
    //             hit_way = i[WAY_IDX_BITS-1:0];
    //         end
    //     end
    // end

endmodule