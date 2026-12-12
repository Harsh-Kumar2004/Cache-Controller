// ============================================================================
// Module 2: sram_subsystem
// Purpose : Wraps the OpenRAM Tag and Data SRAM macros for all ways, plus
//           resettable flip-flop arrays for Valid and Dirty status bits.
// Timing  : Synchronous 1-cycle read latency (matches OpenRAM 1rw macros).
// Default : Config 1 (1 KB, Direct-Mapped, 64 sets, 16-byte line, 22-bit tag)
// ============================================================================
module sram_subsystem #(
    parameter NUM_WAYS   = 1,   // 1 for Direct-Mapped, 2 for 2-Way
    parameter NUM_SETS   = 64,  // 64 (Config 1 & 4), 32 (Config 2), 128 (Config 3)
    parameter INDEX_BITS = 6,   // log2(NUM_SETS)
    parameter TAG_BITS   = 22,  // 22 (Config 1 & 4), 23 (Config 2), 21 (Config 3)
    parameter LINE_BITS  = 128, // 16 bytes per cache line (16 * 8 = 128 bits)
    parameter WMASK_BITS = 16   // 1 write-mask bit per byte in the cache line
)(
    input  wire                             clk,
    input  wire                             rst_n,       // Active-low reset (clears Valid/Dirty)

    // Shared set address (from addr_decoder / FSM)
    input  wire [INDEX_BITS-1:0]            index,

    // Per-way active-high control signals from cache_fsm
    input  wire [NUM_WAYS-1:0]              tag_en,      // 1 = enable Tag SRAM & status read
    input  wire [NUM_WAYS-1:0]              tag_we,      // 1 = write new tag, 0 = read tag
    input  wire [NUM_WAYS-1:0]              data_en,     // 1 = enable Data SRAM
    input  wire [NUM_WAYS-1:0]              data_we,     // 1 = write data, 0 = read data
    input  wire [NUM_WAYS-1:0]              status_we,   // 1 = update Valid & Dirty bits

    // Write data inputs (shared bus; only the way with *_we = 1 writes)
    input  wire [TAG_BITS-1:0]              tag_wdata,
    input  wire [LINE_BITS-1:0]             data_wdata,
    input  wire [WMASK_BITS-1:0]            data_wmask,  // 1 = overwrite that byte, 0 = keep old byte
    input  wire                             valid_wdata,
    input  wire                             dirty_wdata,

    // Read data outputs (all ways packed side-by-side so comparators/muxes see them in parallel)
    output wire [NUM_WAYS*TAG_BITS-1:0]     tag_rdata,
    output wire [NUM_WAYS*LINE_BITS-1:0]    data_rdata,
    output reg  [NUM_WAYS-1:0]              valid_rdata,
    output reg  [NUM_WAYS-1:0]              dirty_rdata
);

    genvar w;
    generate
        for (w = 0; w < NUM_WAYS; w = w + 1) begin : gen_way

            // ----------------------------------------------------------------
            // 1. Convert controller's active-high controls to OpenRAM active-low
            // ----------------------------------------------------------------
            wire tag_csb  = ~tag_en[w];   // 0 = SRAM awake, 1 = SRAM standby
            wire tag_web  = ~tag_we[w];   // 0 = write,      1 = read
            wire data_csb = ~data_en[w];
            wire data_web = ~data_we[w];

            // ----------------------------------------------------------------
            // 2. Tag SRAM Macro (OpenRAM 1rw interface)
            //    During OpenLane synthesis, swap sram_1rw_model for your
            //    generated OpenRAM macro module name.
            // ----------------------------------------------------------------
            sram_1rw_model #(
                .DATA_WIDTH (TAG_BITS),
                .ADDR_WIDTH (INDEX_BITS),
                .NUM_WORDS  (NUM_SETS),
                .WMASK_BITS (1)           // Always write the whole tag at once
            ) u_tag_sram (
                .clk0   (clk),
                .csb0   (tag_csb),
                .web0   (tag_web),
                .wmask0 (1'b1),
                .addr0  (index),
                .din0   (tag_wdata),
                .dout0  (tag_rdata[w*TAG_BITS +: TAG_BITS])
            );

            // ----------------------------------------------------------------
            // 3. Data SRAM Macro (OpenRAM 1rw interface with byte write mask)
            // ----------------------------------------------------------------
            sram_1rw_model #(
                .DATA_WIDTH (LINE_BITS),
                .ADDR_WIDTH (INDEX_BITS),
                .NUM_WORDS  (NUM_SETS),
                .WMASK_BITS (WMASK_BITS)  // 16 mask bits = 1 bit per byte
            ) u_data_sram (
                .clk0   (clk),
                .csb0   (data_csb),
                .web0   (data_web),
                .wmask0 (data_wmask),
                .addr0  (index),
                .din0   (data_wdata),
                .dout0  (data_rdata[w*LINE_BITS +: LINE_BITS])
            );

            // ----------------------------------------------------------------
            // 4. Valid & Dirty Flip-Flops (1 bit per set, per way)
            //    Registered read matches the 1-cycle latency of OpenRAM so
            //    tag_rdata, valid_rdata, and dirty_rdata arrive on the same clock.
            // ----------------------------------------------------------------
            reg [NUM_SETS-1:0] valid_bits;
            reg [NUM_SETS-1:0] dirty_bits;

            always @(posedge clk or negedge rst_n) begin
                if (!rst_n) begin
                    // Clear all sets to invalid and clean on reset
                    valid_bits     <= {NUM_SETS{1'b0}};
                    dirty_bits     <= {NUM_SETS{1'b0}};
                    valid_rdata[w] <= 1'b0;
                    dirty_rdata[w] <= 1'b0;
                end else begin
                    // Write status bits (on write hit or miss refill)
                    if (status_we[w]) begin
                        valid_bits[index] <= valid_wdata;
                        dirty_bits[index] <= dirty_wdata;
                    end

                    // Read status bits on the same clock edge as Tag SRAM read
                    if (tag_en[w] && !tag_we[w]) begin
                        valid_rdata[w] <= valid_bits[index];
                        dirty_rdata[w] <= dirty_bits[index];
                    end
                end
            end

        end
    endgenerate

endmodule