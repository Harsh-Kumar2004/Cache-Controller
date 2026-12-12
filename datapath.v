// ============================================================================
// Module 5: data_datapath
// Purpose : Routes data between CPU (32-bit), Data SRAM (128-bit), and
//           Main Memory (32-bit, 4 beats per 16-byte block).
//           Also builds the 16-bit byte write mask and holds the 128-bit
//           temporary line buffer used during misses.
// Default : Config 1 (1-way, 16-byte line, 32-bit word)
// ============================================================================
module data_datapath #(
    parameter NUM_WAYS         = 1,   // 1 for Direct-Mapped, 2 for 2-Way
    parameter LINE_BITS        = 128, // 16 bytes per cache line
    parameter WORD_BITS        = 32,  // 4 bytes per CPU / Memory word
    parameter WORD_OFFSET_BITS = 2,   // 4 words per line (2^2 = 4)
    parameter WMASK_BITS       = 16,  // 1 write-mask bit per byte
    parameter WAY_IDX_BITS     = 1    // 1 bit covers both 1-way and 2-way
)(
    input  wire                          clk,
    input  wire                          rst_n,

    // Inputs from CPU (latched request) and addr_decoder
    input  wire                          req_we,        // 1 = CPU write, 0 = CPU read
    input  wire [WORD_OFFSET_BITS-1:0]   word_offset,   // Which of the 4 words CPU wants
    input  wire [WORD_BITS-1:0]          cpu_wdata,     // 32-bit word from CPU
    input  wire [WORD_BITS/8-1:0]        cpu_wstrb,     // 4-bit byte enable from CPU

    // Inputs from sram_subsystem, tag_comparator, and replacement_unit
    input  wire [NUM_WAYS*LINE_BITS-1:0] data_rdata,    // 128-bit lines from all Data SRAMs
    input  wire [WAY_IDX_BITS-1:0]       hit_way,       // Way that got a hit
    input  wire [WAY_IDX_BITS-1:0]       victim_way,    // Way chosen for eviction on a miss

    // Input from Main Memory
    input  wire [WORD_BITS-1:0]          mem_rdata,     // 1 incoming word during refill

    // Control signals from cache_fsm
    input  wire [WORD_OFFSET_BITS-1:0]   beat_idx,            // Word counter (0..3) for memory transfers
    input  wire                          buf_load_victim,     // 1 = copy dirty victim line into line_buf
    input  wire                          buf_write_beat,      // 1 = save incoming mem_rdata into line_buf[beat_idx]
    input  wire                          sram_wdata_from_buf, // 0 = write hit (CPU word), 1 = refill (full line_buf)
    input  wire                          cpu_rdata_from_buf,  // 0 = read hit (SRAM),      1 = read miss (line_buf)

    // Outputs to CPU, Data SRAM, and Main Memory
    output wire [WORD_BITS-1:0]          cpu_rdata,     // 32-bit word returned to CPU
    output wire [LINE_BITS-1:0]          sram_wdata,    // 128-bit data going into Data SRAM
    output wire [WMASK_BITS-1:0]         sram_wmask,    // 16-bit byte mask going into Data SRAM
    output wire [WORD_BITS-1:0]          mem_wdata      // 32-bit word sent to Main Memory during write-back
);

    localparam WORDS_PER_LINE = LINE_BITS / WORD_BITS; // 4 words
    localparam BYTES_PER_WORD = WORD_BITS / 8;         // 4 bytes

    // ------------------------------------------------------------------------
    // 1. Pick the hit line and victim line from Data SRAM outputs
    //    For 1-way, there is only one line so no mux is built.
    //    For 2-way, builds a 2-to-1 mux for each.
    // ------------------------------------------------------------------------
    wire [LINE_BITS-1:0] hit_line;
    wire [LINE_BITS-1:0] victim_line;

    generate
        if (NUM_WAYS == 1) begin : gen_one_way_mux
            assign hit_line    = data_rdata;
            assign victim_line = data_rdata;
        end else begin : gen_multi_way_mux
            assign hit_line    = data_rdata[hit_way*LINE_BITS    +: LINE_BITS];
            assign victim_line = data_rdata[victim_way*LINE_BITS +: LINE_BITS];
        end
    endgenerate

    // ------------------------------------------------------------------------
    // 2. Temporary 128-bit Line Buffer (used during Write-Back and Refill)
    // ------------------------------------------------------------------------
    reg [LINE_BITS-1:0] line_buf;

    // On a Write Miss, when Main Memory sends the word the CPU wants to modify,
    // blend the CPU's active bytes right into the incoming memory word.
    reg [WORD_BITS-1:0] refill_word;
    integer b;
    always @(*) begin
        for (b = 0; b < BYTES_PER_WORD; b = b + 1) begin
            if (req_we && (beat_idx == word_offset) && cpu_wstrb[b])
                refill_word[b*8 +: 8] = cpu_wdata[b*8 +: 8];
            else
                refill_word[b*8 +: 8] = mem_rdata[b*8 +: 8];
        end
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            line_buf <= {LINE_BITS{1'b0}};
        end else if (buf_load_victim) begin
            // Save the whole dirty line before streaming it to Main Memory
            line_buf <= victim_line;
        end else if (buf_write_beat) begin
            // Store one incoming 32-bit word into slot 'beat_idx' (0..3)
            line_buf[beat_idx*WORD_BITS +: WORD_BITS] <= refill_word;
        end
    end

    // ------------------------------------------------------------------------
    // 3. CPU Read Path: pick the requested 32-bit word for cpu_rdata
    // ------------------------------------------------------------------------
    wire [LINE_BITS-1:0] read_source_line;
    assign read_source_line = cpu_rdata_from_buf ? line_buf : hit_line;
    assign cpu_rdata        = read_source_line[word_offset*WORD_BITS +: WORD_BITS];

    // ------------------------------------------------------------------------
    // 4. Data SRAM Write Path: Write Hit vs. Full-Line Refill
    // ------------------------------------------------------------------------
    // Repeat cpu_wdata 4 times across the 128-bit bus; hit_wmask ensures
    // ONLY the target word's selected bytes get written into SRAM.
    wire [LINE_BITS-1:0]  hit_wdata = {WORDS_PER_LINE{cpu_wdata}};
    wire [WMASK_BITS-1:0] hit_wmask = ({{(WMASK_BITS-BYTES_PER_WORD){1'b0}}, cpu_wstrb})
                                      << (word_offset * BYTES_PER_WORD);

    assign sram_wdata = sram_wdata_from_buf ? line_buf             : hit_wdata;
    assign sram_wmask = sram_wdata_from_buf ? {WMASK_BITS{1'b1}}   : hit_wmask;

    // ------------------------------------------------------------------------
    // 5. Main Memory Write Path: send 1 word at a time from line_buf
    // ------------------------------------------------------------------------
    assign mem_wdata = line_buf[beat_idx*WORD_BITS +: WORD_BITS];

endmodule