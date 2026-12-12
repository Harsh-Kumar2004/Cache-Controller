// ============================================================================
// Top-Level Module: cache_top
// Purpose : Structural wrapper connecting all 6 cache controller modules.
//
// Parameter Cheat Sheet for Your 4 Project Configurations (16-Byte Block):
//   Config 1 (1 KB, 1-Way): NUM_WAYS=1, NUM_SETS=64,  INDEX_BITS=6, TAG_BITS=22
//   Config 2 (1 KB, 2-Way): NUM_WAYS=2, NUM_SETS=32,  INDEX_BITS=5, TAG_BITS=23
//   Config 3 (2 KB, 1-Way): NUM_WAYS=1, NUM_SETS=128, INDEX_BITS=7, TAG_BITS=21
//   Config 4 (2 KB, 2-Way): NUM_WAYS=2, NUM_SETS=64,  INDEX_BITS=6, TAG_BITS=22
// ============================================================================
module cache_top #(
    parameter ADDR_WIDTH       = 32,
    parameter WORD_BITS        = 32,
    parameter LINE_BITS        = 128, // 16 bytes per cache line (4 words)
    parameter BYTE_OFFSET_BITS = 2,   // 4 bytes per word
    parameter WORD_OFFSET_BITS = 2,   // 4 words per line
    parameter NUM_WAYS         = 1,   // 1 = Direct-Mapped, 2 = 2-Way
    parameter NUM_SETS         = 64,  // Number of sets (rows per way)
    parameter INDEX_BITS       = 6,   // log2(NUM_SETS)
    parameter TAG_BITS         = 22,  // ADDR_WIDTH - INDEX_BITS - 4
    parameter WAY_IDX_BITS     = 1,   // 1 bit covers both 1-way and 2-way
    parameter WMASK_BITS       = 16   // 1 byte-mask bit per byte in a line
)(
    input  wire                   clk,
    input  wire                   rst_n,

    // CPU Side Interface
    input  wire                   cpu_req,
    input  wire                   cpu_we,
    input  wire [ADDR_WIDTH-1:0]  cpu_addr,
    input  wire [WORD_BITS-1:0]   cpu_wdata,
    input  wire [WORD_BITS/8-1:0] cpu_wstrb,
    output wire [WORD_BITS-1:0]   cpu_rdata,
    output wire                   cpu_ready,

    // Main Memory Side Interface (32-bit word transfers, 4 beats per line)
    output wire                   mem_req,
    output wire                   mem_we,
    output wire [ADDR_WIDTH-1:0]  mem_addr,
    output wire [WORD_BITS-1:0]   mem_wdata,
    input  wire [WORD_BITS-1:0]   mem_rdata,
    input  wire                   mem_ready
);

    // ========================================================================
    // Internal Wires Connecting the 6 Modules
    // ========================================================================

    // Request latch registers (captured in IDLE so inputs stay stable during misses)
    reg [ADDR_WIDTH-1:0]  req_addr_reg;
    reg                   req_we_reg;
    reg [WORD_BITS-1:0]   req_wdata_reg;
    reg [WORD_BITS/8-1:0] req_wstrb_reg;

    // Victim tag register (captured on dirty miss for WRITE_BACK address)
    reg [TAG_BITS-1:0]    victim_tag_reg;

    // Decoded address fields (from Module 1)
    wire [ADDR_WIDTH-1:0]       active_addr;
    wire [TAG_BITS-1:0]         tag;
    wire [INDEX_BITS-1:0]       index;
    wire [WORD_OFFSET_BITS-1:0] word_offset;

    // Storage outputs (from Module 2)
    wire [NUM_WAYS*TAG_BITS-1:0]  tag_rdata;
    wire [NUM_WAYS*LINE_BITS-1:0] data_rdata;
    wire [NUM_WAYS-1:0]           valid_rdata;
    wire [NUM_WAYS-1:0]           dirty_rdata;

    // Hit checker and victim picker outputs (from Modules 3 & 4)
    wire                    cache_hit;
    wire [WAY_IDX_BITS-1:0] hit_way;
    wire [WAY_IDX_BITS-1:0] victim_way;

    // Datapath write outputs (from Module 5 to Module 2)
    wire [LINE_BITS-1:0]  sram_wdata;
    wire [WMASK_BITS-1:0] sram_wmask;

    // FSM control wires (from Module 6 to everything else)
    wire                        use_live_addr;
    wire                        latch_req;
    wire                        latch_victim_tag;
    wire [NUM_WAYS-1:0]         tag_en;
    wire [NUM_WAYS-1:0]         tag_we;
    wire [NUM_WAYS-1:0]         data_en;
    wire [NUM_WAYS-1:0]         data_we;
    wire [NUM_WAYS-1:0]         status_we;
    wire                        valid_wdata;
    wire                        dirty_wdata;
    wire                        lru_update_en;
    wire [WAY_IDX_BITS-1:0]     lru_used_way;
    wire [WORD_OFFSET_BITS-1:0] beat_idx;
    wire                        buf_load_victim;
    wire                        buf_write_beat;
    wire                        sram_wdata_from_buf;
    wire                        cpu_rdata_from_buf;

    // ========================================================================
    // Small Top-Level Helpers (Request Latch, Victim Tag Latch, Mem Address)
    // ========================================================================

    // Pick the victim way's stored tag from the flattened tag_rdata bus
    wire [TAG_BITS-1:0] victim_tag_mux;
    generate
        if (NUM_WAYS == 1) begin : gen_vtag_1way
            assign victim_tag_mux = tag_rdata;
        end else begin : gen_vtag_nway
            assign victim_tag_mux = tag_rdata[victim_way*TAG_BITS +: TAG_BITS];
        end
    endgenerate

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            req_addr_reg   <= {ADDR_WIDTH{1'b0}};
            req_we_reg     <= 1'b0;
            req_wdata_reg  <= {WORD_BITS{1'b0}};
            req_wstrb_reg  <= {(WORD_BITS/8){1'b0}};
            victim_tag_reg <= {TAG_BITS{1'b0}};
        end else begin
            if (latch_req) begin
                req_addr_reg  <= cpu_addr;
                req_we_reg    <= cpu_we;
                req_wdata_reg <= cpu_wdata;
                req_wstrb_reg <= cpu_wstrb;
            end
            if (latch_victim_tag) begin
                victim_tag_reg <= victim_tag_mux;
            end
        end
    end

    // In IDLE use the live CPU address to start the SRAM read immediately;
    // in all other states use the saved address.
    assign active_addr = use_live_addr ? cpu_addr : req_addr_reg;

    // Build Main Memory word address:
    //   mem_we = 1 (WRITE_BACK) -> use old victim_tag_reg
    //   mem_we = 0 (ALLOCATE)   -> use new requested tag
    assign mem_addr = { (mem_we ? victim_tag_reg : tag),
                        index,
                        beat_idx,
                        {BYTE_OFFSET_BITS{1'b0}} };

    // ========================================================================
    // Instantiate the 6 Modules
    // ========================================================================

    // Module 1: Address Splitter
    addr_decoder #(
        .ADDR_WIDTH       (ADDR_WIDTH),
        .BYTE_OFFSET_BITS (BYTE_OFFSET_BITS),
        .WORD_OFFSET_BITS (WORD_OFFSET_BITS),
        .INDEX_BITS       (INDEX_BITS),
        .TAG_BITS         (TAG_BITS)
    ) u_addr_decoder (
        .cpu_addr    (active_addr),
        .tag         (tag),
        .index       (index),
        .word_offset (word_offset),
        .byte_offset () // Unused here because CPU supplies 4-bit cpu_wstrb
    );

    // Module 2: Storage Warehouse (Tag SRAM, Data SRAM, Valid & Dirty FFs)
    sram_subsystem #(
        .NUM_WAYS   (NUM_WAYS),
        .NUM_SETS   (NUM_SETS),
        .INDEX_BITS (INDEX_BITS),
        .TAG_BITS   (TAG_BITS),
        .LINE_BITS  (LINE_BITS),
        .WMASK_BITS (WMASK_BITS)
    ) u_sram_subsystem (
        .clk         (clk),
        .rst_n       (rst_n),
        .index       (index),
        .tag_en      (tag_en),
        .tag_we      (tag_we),
        .data_en     (data_en),
        .data_we     (data_we),
        .status_we   (status_we),
        .tag_wdata   (tag),
        .data_wdata  (sram_wdata),
        .data_wmask  (sram_wmask),
        .valid_wdata (valid_wdata),
        .dirty_wdata (dirty_wdata),
        .tag_rdata   (tag_rdata),
        .data_rdata  (data_rdata),
        .valid_rdata (valid_rdata),
        .dirty_rdata (dirty_rdata)
    );

    // Module 3: Hit Checker
    tag_comparator #(
        .NUM_WAYS     (NUM_WAYS),
        .TAG_BITS     (TAG_BITS),
        .WAY_IDX_BITS (WAY_IDX_BITS)
    ) u_tag_comparator (
        .cpu_tag     (tag),
        .tag_rdata   (tag_rdata),
        .valid_rdata (valid_rdata),
        .way_hit     (), // Unused: cache_fsm builds its own 1-hot enable from target_way
        .cache_hit   (cache_hit),
        .hit_way     (hit_way)
    );

    // Module 4: Victim Picker (Direct-Mapped = 0, 2-Way = 1-bit LRU)
    replacement_unit #(
        .NUM_WAYS     (NUM_WAYS),
        .NUM_SETS     (NUM_SETS),
        .INDEX_BITS   (INDEX_BITS),
        .WAY_IDX_BITS (WAY_IDX_BITS)
    ) u_replacement_unit (
        .clk         (clk),
        .rst_n       (rst_n),
        .index       (index),
        .valid_rdata (valid_rdata),
        .update_en   (lru_update_en),
        .used_way    (lru_used_way),
        .victim_way  (victim_way)
    );

    // Module 5: Data Router, Write-Mask Generator & 128-bit Line Buffer
    data_datapath #(
        .NUM_WAYS         (NUM_WAYS),
        .LINE_BITS        (LINE_BITS),
        .WORD_BITS        (WORD_BITS),
        .WORD_OFFSET_BITS (WORD_OFFSET_BITS),
        .WMASK_BITS       (WMASK_BITS),
        .WAY_IDX_BITS     (WAY_IDX_BITS)
    ) u_data_datapath (
        .clk                 (clk),
        .rst_n               (rst_n),
        .req_we              (req_we_reg),
        .word_offset         (word_offset),
        .cpu_wdata           (req_wdata_reg),
        .cpu_wstrb           (req_wstrb_reg),
        .data_rdata          (data_rdata),
        .hit_way             (hit_way),
        .victim_way          (victim_way),
        .mem_rdata           (mem_rdata),
        .beat_idx            (beat_idx),
        .buf_load_victim     (buf_load_victim),
        .buf_write_beat      (buf_write_beat),
        .sram_wdata_from_buf (sram_wdata_from_buf),
        .cpu_rdata_from_buf  (cpu_rdata_from_buf),
        .cpu_rdata           (cpu_rdata),
        .sram_wdata          (sram_wdata),
        .sram_wmask          (sram_wmask),
        .mem_wdata           (mem_wdata)
    );

    // Module 6: Central State Machine (The Brain)
    cache_fsm #(
        .NUM_WAYS         (NUM_WAYS),
        .WORD_OFFSET_BITS (WORD_OFFSET_BITS),
        .WAY_IDX_BITS     (WAY_IDX_BITS)
    ) u_cache_fsm (
        .clk                 (clk),
        .rst_n               (rst_n),
        .cpu_req             (cpu_req),
        .req_we              (req_we_reg),
        .cpu_ready           (cpu_ready),
        .cache_hit           (cache_hit),
        .hit_way             (hit_way),
        .victim_way          (victim_way),
        .valid_rdata         (valid_rdata),
        .dirty_rdata         (dirty_rdata),
        .mem_ready           (mem_ready),
        .mem_req             (mem_req),
        .mem_we              (mem_we),
        .use_live_addr       (use_live_addr),
        .latch_req           (latch_req),
        .latch_victim_tag    (latch_victim_tag),
        .tag_en              (tag_en),
        .tag_we              (tag_we),
        .data_en             (data_en),
        .data_we             (data_we),
        .status_we           (status_we),
        .valid_wdata         (valid_wdata),
        .dirty_wdata         (dirty_wdata),
        .lru_update_en       (lru_update_en),
        .lru_used_way        (lru_used_way),
        .beat_idx            (beat_idx),
        .buf_load_victim     (buf_load_victim),
        .buf_write_beat      (buf_write_beat),
        .sram_wdata_from_buf (sram_wdata_from_buf),
        .cpu_rdata_from_buf  (cpu_rdata_from_buf)
    );

endmodule