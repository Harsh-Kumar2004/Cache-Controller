// ============================================================================
// Module 4: replacement_unit
// Purpose : Decides which way to replace on a cache miss (victim_way).
//           - For 1-way (Direct-Mapped): builds zero flip-flops, always outputs 0.
//           - For 2-way (Set-Associative): uses 1-bit LRU per set, preferring
//             any empty (invalid) way before evicting a valid line.
// Default : Config 1 (1 KB, Direct-Mapped, 64 sets)
// ============================================================================
module replacement_unit #(
    parameter NUM_WAYS     = 1,   // 1 for Direct-Mapped, 2 for 2-Way
    parameter NUM_SETS     = 64,  // 64 (Config 1 & 4), 32 (Config 2), 128 (Config 3)
    parameter INDEX_BITS   = 6,   // log2(NUM_SETS)
    parameter WAY_IDX_BITS = 1    // 1 bit is enough for 1-way and 2-way
)(
    input  wire                    clk,
    input  wire                    rst_n,       // Active-low reset

    input  wire [INDEX_BITS-1:0]   index,       // Current set being accessed
    input  wire [NUM_WAYS-1:0]     valid_rdata, // Valid bits of the current set

    // Update control from cache_fsm (pulsed on every hit or completed refill)
    input  wire                    update_en,   // 1 = record that 'used_way' was just used
    input  wire [WAY_IDX_BITS-1:0] used_way,    // Which way was just hit or refilled

    // Output telling cache_fsm which slot to overwrite on a miss
    output wire [WAY_IDX_BITS-1:0] victim_way
);

    generate
        if (NUM_WAYS == 1) begin : gen_direct_mapped
            // ----------------------------------------------------------------
            // Direct-Mapped: only Way 0 exists, so no replacement logic needed.
            // OpenLane will synthesize zero logic gates/flip-flops here.
            // ----------------------------------------------------------------
            assign victim_way = {WAY_IDX_BITS{1'b0}};

        end else begin : gen_two_way_lru
            // ----------------------------------------------------------------
            // 2-Way Set-Associative: 1-bit LRU array (1 flip-flop per set).
            // Meaning of lru_bit[s]:
            //   0 -> Way 0 is the older (least recently used) way
            //   1 -> Way 1 is the older (least recently used) way
            // ----------------------------------------------------------------
            reg [NUM_SETS-1:0] lru_bit;

            always @(posedge clk or negedge rst_n) begin
                if (!rst_n) begin
                    // On reset, default all sets to treat Way 0 as the first victim
                    lru_bit <= {NUM_SETS{1'b0}};
                end else if (update_en) begin
                    // Whichever way was just used is now the MOST recent,
                    // so the OTHER way (~used_way) becomes the LEAST recent.
                    lru_bit[index] <= ~used_way[0];
                end
            end

            // Priority choice for victim:
            //   1. Empty Way 0 -> pick 0
            //   2. Empty Way 1 -> pick 1
            //   3. Both full   -> pick the older way stored in lru_bit
            assign victim_way = (!valid_rdata[0]) ? 1'b0 :
                                (!valid_rdata[1]) ? 1'b1 :
                                                    lru_bit[index];
        end
    endgenerate

endmodule