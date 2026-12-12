// ============================================================================
// Module 6: cache_fsm
// Purpose : The central state machine (brain) of the cache controller.
//           Sequences SRAM reads/writes, CPU handshakes, LRU updates, and
//           4-beat Main Memory transfers for Write-Back and Refill.
// Default : Config 1 (1-way, 16-byte line = 4 words per line)
// ============================================================================
module cache_fsm #(
    parameter NUM_WAYS         = 1, // 1 for Direct-Mapped, 2 for 2-Way
    parameter WORD_OFFSET_BITS = 2, // 2 bits -> 4 words (beats 0..3) per block
    parameter WAY_IDX_BITS     = 1  // 1 bit covers both 1-way and 2-way
)(
    input  wire                        clk,
    input  wire                        rst_n,

    // Handshake with CPU
    input  wire                        cpu_req,      // 1 = CPU wants a read or write
    input  wire                        req_we,       // Latched cpu_we (1 = write, 0 = read)
    output reg                         cpu_ready,    // 1 = request finished (data valid on reads)

    // Status inputs from Modules 2, 3, and 4
    input  wire                        cache_hit,    // From tag_comparator
    input  wire [WAY_IDX_BITS-1:0]     hit_way,      // From tag_comparator
    input  wire [WAY_IDX_BITS-1:0]     victim_way,   // From replacement_unit
    input  wire [NUM_WAYS-1:0]         valid_rdata,  // From sram_subsystem
    input  wire [NUM_WAYS-1:0]         dirty_rdata,  // From sram_subsystem

    // Handshake with Main Memory
    input  wire                        mem_ready,    // 1 = Main Memory finished 1 word transfer
    output reg                         mem_req,      // 1 = request a Main Memory transfer
    output reg                         mem_we,       // 1 = write to memory, 0 = read from memory

    // Latch controls for cache_top registers
    output reg                         use_live_addr,    // 1 in IDLE (use cpu_addr), 0 otherwise (use latched)
    output reg                         latch_req,        // 1 = save cpu_addr/we/wdata/wstrb on this clock
    output reg                         latch_victim_tag, // 1 = save victim's old tag for WRITE_BACK address

    // Control outputs to Module 2 (sram_subsystem)
    output reg  [NUM_WAYS-1:0]         tag_en,
    output reg  [NUM_WAYS-1:0]         tag_we,
    output reg  [NUM_WAYS-1:0]         data_en,
    output reg  [NUM_WAYS-1:0]         data_we,
    output reg  [NUM_WAYS-1:0]         status_we,
    output reg                         valid_wdata,
    output reg                         dirty_wdata,

    // Control outputs to Module 4 (replacement_unit)
    output reg                         lru_update_en,
    output reg  [WAY_IDX_BITS-1:0]     lru_used_way,

    // Control outputs to Module 5 (data_datapath)
    output reg  [WORD_OFFSET_BITS-1:0] beat_idx,            // Word counter (0..3) during memory transfers
    output reg                         buf_load_victim,     // 1 = copy dirty victim line into line_buf
    output reg                         buf_write_beat,      // 1 = write incoming mem_rdata into line_buf
    output reg                         sram_wdata_from_buf, // 0 = CPU write hit, 1 = full-line refill
    output reg                         cpu_rdata_from_buf   // 0 = read hit (SRAM), 1 = read miss (line_buf)
);

    // ------------------------------------------------------------------------
    // State encoding (6 states -> 3-bit state register)
    // ------------------------------------------------------------------------
    localparam [2:0] S_IDLE         = 3'd0;
    localparam [2:0] S_COMPARE_TAG  = 3'd1;
    localparam [2:0] S_WRITE_HIT    = 3'd2;
    localparam [2:0] S_WRITE_BACK   = 3'd3;
    localparam [2:0] S_ALLOCATE     = 3'd4;
    localparam [2:0] S_REFILL_WRITE = 3'd5;

    // Last word index in a cache line (2'd3 for 4 words per line)
    localparam [WORD_OFFSET_BITS-1:0] LAST_BEAT = {WORD_OFFSET_BITS{1'b1}};

    reg [2:0]              state;
    reg [2:0]              next_state;
    reg [WAY_IDX_BITS-1:0] target_way; // Remembers which way to write/replace across states

    // ------------------------------------------------------------------------
    // Helper 1: Check whether the chosen victim slot is both Valid AND Dirty
    // ------------------------------------------------------------------------
    wire victim_is_dirty;
    generate
        if (NUM_WAYS == 1) begin : gen_dirty_1way
            assign victim_is_dirty = valid_rdata[0] && dirty_rdata[0];
        end else begin : gen_dirty_nway
            assign victim_is_dirty = valid_rdata[victim_way] && dirty_rdata[victim_way];
        end
    endgenerate

    // ------------------------------------------------------------------------
    // Helper 2: Convert binary target_way (0 or 1) into a 1-hot SRAM enable
    //           Example (2-way): target_way=0 -> 2'b01, target_way=1 -> 2'b10
    // ------------------------------------------------------------------------
    wire [NUM_WAYS-1:0] target_way_onehot;
    generate
        if (NUM_WAYS == 1) begin : gen_onehot_1way
            assign target_way_onehot = 1'b1;
        end else begin : gen_onehot_nway
            assign target_way_onehot = {{(NUM_WAYS-1){1'b0}}, 1'b1} << target_way;
        end
    endgenerate

    // ------------------------------------------------------------------------
    // Block 1 (Sequential): State, target_way, and beat_idx flip-flops
    // ------------------------------------------------------------------------
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state      <= S_IDLE;
            target_way <= {WAY_IDX_BITS{1'b0}};
            beat_idx   <= {WORD_OFFSET_BITS{1'b0}};
        end else begin
            state <= next_state;

            // Lock in the target way and reset the word counter when leaving COMPARE_TAG
            if (state == S_COMPARE_TAG) begin
                if (cache_hit && req_we) begin
                    target_way <= hit_way;
                end else if (!cache_hit) begin
                    target_way <= victim_way;
                    beat_idx   <= {WORD_OFFSET_BITS{1'b0}};
                end
            end

            // Advance word counter (0 -> 1 -> 2 -> 3) each time Main Memory accepts/sends a word
            if ((state == S_WRITE_BACK || state == S_ALLOCATE) && mem_ready) begin
                if (beat_idx == LAST_BEAT)
                    beat_idx <= {WORD_OFFSET_BITS{1'b0}};
                else
                    beat_idx <= beat_idx + 1'b1;
            end
        end
    end

    // ------------------------------------------------------------------------
    // Block 2 (Combinational): Next-state logic and all control outputs
    // ------------------------------------------------------------------------
    always @(*) begin
        // Safe defaults (everything OFF -> prevents accidental writes and latches)
        next_state          = state;
        cpu_ready           = 1'b0;
        mem_req             = 1'b0;
        mem_we              = 1'b0;
        use_live_addr       = 1'b0;
        latch_req           = 1'b0;
        latch_victim_tag    = 1'b0;
        tag_en              = {NUM_WAYS{1'b0}};
        tag_we              = {NUM_WAYS{1'b0}};
        data_en             = {NUM_WAYS{1'b0}};
        data_we             = {NUM_WAYS{1'b0}};
        status_we           = {NUM_WAYS{1'b0}};
        valid_wdata         = 1'b0;
        dirty_wdata         = 1'b0;
        lru_update_en       = 1'b0;
        lru_used_way        = {WAY_IDX_BITS{1'b0}};
        buf_load_victim     = 1'b0;
        buf_write_beat      = 1'b0;
        sram_wdata_from_buf = 1'b0;
        cpu_rdata_from_buf  = 1'b0;

        case (state)
            // ----------------------------------------------------------------
            // Wait for CPU request; start synchronous Tag + Data SRAM reads
            // ----------------------------------------------------------------
            S_IDLE: begin
                use_live_addr = 1'b1;
                if (cpu_req) begin
                    latch_req  = 1'b1;
                    tag_en     = {NUM_WAYS{1'b1}}; // Read all ways in parallel
                    data_en    = {NUM_WAYS{1'b1}};
                    next_state = S_COMPARE_TAG;
                end
            end

            // ----------------------------------------------------------------
            // Tag + Data SRAM outputs are ready -> decide Hit or Miss
            // ----------------------------------------------------------------
            S_COMPARE_TAG: begin
                if (cache_hit) begin
                    if (!req_we) begin
                        // READ HIT: return word immediately and update LRU
                        cpu_rdata_from_buf = 1'b0;
                        cpu_ready          = 1'b1;
                        lru_update_en      = 1'b1;
                        lru_used_way       = hit_way;
                        next_state         = S_IDLE;
                    end else begin
                        // WRITE HIT: move to WRITE_HIT so single-port SRAM can write
                        next_state = S_WRITE_HIT;
                    end
                end else begin
                    if (victim_is_dirty) begin
                        // DIRTY MISS: save victim line & tag before evicting
                        buf_load_victim  = 1'b1;
                        latch_victim_tag = 1'b1;
                        next_state       = S_WRITE_BACK;
                    end else begin
                        // CLEAN MISS: go straight to fetching the new block
                        next_state = S_ALLOCATE;
                    end
                end
            end

            // ----------------------------------------------------------------
            // Write CPU word into winning way's Data SRAM and set Dirty = 1
            // ----------------------------------------------------------------
            S_WRITE_HIT: begin
                data_en             = target_way_onehot;
                data_we             = target_way_onehot;
                status_we           = target_way_onehot;
                valid_wdata         = 1'b1;
                dirty_wdata         = 1'b1;
                sram_wdata_from_buf = 1'b0; // Use CPU word + byte write mask
                lru_update_en       = 1'b1;
                lru_used_way        = target_way;
                cpu_ready           = 1'b1;
                next_state          = S_IDLE;
            end

            // ----------------------------------------------------------------
            // Stream dirty victim block (4 words) from line_buf to Main Memory
            // ----------------------------------------------------------------
            S_WRITE_BACK: begin
                mem_req = 1'b1;
                mem_we  = 1'b1;
                if (mem_ready && (beat_idx == LAST_BEAT)) begin
                    next_state = S_ALLOCATE;
                end
            end

            // ----------------------------------------------------------------
            // Fetch missing block (4 words) from Main Memory into line_buf
            // ----------------------------------------------------------------
            S_ALLOCATE: begin
                mem_req = 1'b1;
                mem_we  = 1'b0;
                if (mem_ready) begin
                    buf_write_beat = 1'b1; // Save incoming word (and merge CPU write if req_we)
                    if (beat_idx == LAST_BEAT) begin
                        next_state = S_REFILL_WRITE;
                    end
                end
            end

            // ----------------------------------------------------------------
            // Write completed line_buf + new tag into SRAM and finish request
            // ----------------------------------------------------------------
            S_REFILL_WRITE: begin
                tag_en              = target_way_onehot;
                tag_we              = target_way_onehot;
                data_en             = target_way_onehot;
                data_we             = target_way_onehot;
                status_we           = target_way_onehot;
                valid_wdata         = 1'b1;
                dirty_wdata         = req_we; // 1 if Write Miss, 0 if Read Miss
                sram_wdata_from_buf = 1'b1;   // Write full 128-bit line_buf (mask = all 1s)
                lru_update_en       = 1'b1;
                lru_used_way        = target_way;
                cpu_rdata_from_buf  = 1'b1;   // On Read Miss, hand word straight from line_buf
                cpu_ready           = 1'b1;
                next_state          = S_IDLE;
            end

            default: next_state = S_IDLE;
        endcase
    end

endmodule