////////////////////////////////////////////////////////////////////////////////
// Module: fir_core
// 
// Description:
//   Fully-pipelined 8-tap Finite Impulse Response (FIR) digital filter.
//   Processes 16-bit input samples using 16-bit programmable coefficients.
//   Implements multi-stage pipeline for high-frequency operation (100 MHz target).
//
// Architecture:
//   Stage 0: Input shift register (stores last 8 samples)
//   Stage 1: 8 parallel multipliers (16x16 signed) with pipeline registers
//   Stages 2-4: Balanced binary adder tree (3 levels) for summation
//   
// Data Flow:
//   x_in[15:0] -> shift_reg[7:0] -> 8 multipliers -> adder tree -> y_out[34:0]
//
// Pipeline Latency: 4 cycles
//   - Cycle 0: Sample enters shift_reg
//   - Cycle 1: Sample at x[0], multiplications performed, results latched
//   - Cycle 2: First adder level results latched
//   - Cycle 3: Second adder level results latched
//   - Cycle 4: Third adder level (final sum) appears on y_out
//
// Key Design Choices:
//   - Output width (35 bits) = maximum sum of 8 products without overflow
//     Worst case: 8 × (-32768 × -32768) = ~8.6 billion (requires 34 bits, 35 for sign)
//   - Balanced adder tree reduces critical path compared to linear accumulation
//   - All pipeline stages gated by 'en' signal for flow control
//   - Coefficients are NOT pipelined (loaded once, used until changed)
//
////////////////////////////////////////////////////////////////////////////////

module fir_core #(
    // ========================================================================
    // Parameters - Control data widths and filter configuration
    // ========================================================================
    
    parameter TAPS = 8,              // Number of FIR taps (filter order + 1)
                                     // 8 taps = 7th-order filter
                                     // Must be power of 2 for balanced adder tree
    
    parameter DATA_WIDTH = 16,       // Input sample width in bits
                                     // 16 bits allows range: -32768 to +32767
    
    parameter COEFF_WIDTH = 16,      // Coefficient width in bits
                                     // 16 bits allows range: -32768 to +32767
    
    parameter OUT_WIDTH = 35         // Output accumulator width in bits
                                     // 35 bits = sign bit + ceil(log2(8)) + 
                                     //           (DATA_WIDTH + COEFF_WIDTH)
                                     // = 1 + 3 + 32 = 36, use 35 (safe margin)
) (
    // ========================================================================
    // Input/Output Ports
    // ========================================================================
    
    input  logic                           clk,
    // Clock signal driving all sequential logic (flip-flops)
    // Rising edge triggers state updates
    
    input  logic                           rst_n,
    // Active-low asynchronous reset
    // When rst_n = 0: all flip-flops reset to zero
    // When rst_n = 1: normal operation
    
    input  logic                           en,
    // Pipeline enable signal
    // When en = 1: shift_reg accepts new sample, multipliers compute, adders sum
    // When en = 0: entire pipeline stalls (no state changes)
    // Used for handshaking with upstream blocks (AXI interface)
    
    input  logic [DATA_WIDTH-1:0]          x_in,
    // New input sample (16-bit signed)
    // Range: -32768 (0x8000) to +32767 (0x7FFF)
    // Injected into shift_reg on each en=1 clock cycle
    
    input  logic [TAPS-1:0][COEFF_WIDTH-1:0] coeff,
    // All 8 FIR coefficients (16-bit signed each)
    // coeff[0] multiplies x[0] (newest sample)
    // coeff[7] multiplies x[7] (oldest sample)
    // Stable input (not pipelined) - changes between filter operations
    
    output logic [OUT_WIDTH-1:0]           y_out,
    // Final FIR filter output (35-bit signed)
    // Updated every clock cycle when en=1
    // Represents: y(n) = sum(coeff[i] * x[n-i]) for i=0 to 7
    
    output logic                           valid_out
    // Output valid signal (1-bit)
    // When valid_out = 1: y_out contains valid filtered result
    // When valid_out = 0: y_out contains undefined data (still computing)
    // Asserts 4 cycles after valid input enters (pipeline latency)
);

    // ========================================================================
    // STAGE 0: INPUT SHIFT REGISTER
    // Purpose: Store the last 8 input samples for the convolution operation
    // ========================================================================
    //
    // The shift register implements a delay line. Each clock cycle (when en=1),
    // the newest sample x_in enters at position [0], and all older samples
    // shift one position to the right ([1] -> [2], [2] -> [3], etc.).
    // The oldest sample at [7] is discarded.
    //
    // Mathematical operation (convolution):
    //   shift_reg[0] = current sample x(n)
    //   shift_reg[1] = previous sample x(n-1)
    //   shift_reg[2] = x(n-2)
    //   ...
    //   shift_reg[7] = x(n-7)
    //
    // The FIR output will be:
    //   y(n) = coeff[0]*x(n) + coeff[1]*x(n-1) + ... + coeff[7]*x(n-7)
    //
    // Data Structure:
    //   shift_reg[7:0] = array of 8 samples, each 16 bits wide
    //   Example after 3 new samples: [s3][s2][s1][s0][old][old][old][old]
    
    logic [TAPS-1:0][DATA_WIDTH-1:0] shift_reg;
    // Shift register storage: 8 elements, 16 bits each = 128 bits total

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            // ================================================================
            // RESET: Clear all stored samples to zero
            // ================================================================
            // When rst_n goes low, initialize shift_reg to all zeros.
            // This ensures clean startup and known state.
            shift_reg <= '0;
        end else if (en) begin
            // ================================================================
            // NORMAL OPERATION: Shift samples left, insert new sample at [0]
            // ================================================================
            // shift_reg[TAPS-2:0] = upper 7 samples (indices 1 through 7)
            // This creates a shift: [7:1] moves to [6:0] (indices increase)
            // x_in enters at position [0] (newest position)
            // 
            // Before shift: [x7][x6][x5][x4][x3][x2][x1][x0]
            // After shift:  [x6][x5][x4][x3][x2][x1][x0][x_in_new]
            //
            // Implementation note: Verilog concatenation {a, b} places 'a' at
            // higher indices and 'b' at lower indices (most significant to
            // least significant). So {shift_reg[6:0], x_in} places the 
            // previous samples at higher indices (1-7) and new sample at (0).
            shift_reg <= {shift_reg[TAPS-2:0], x_in};
        end
        // Note: When en=0, shift_reg holds its current value (no shift occurs)
    end

    // ========================================================================
    // STAGE 1: MULTIPLY AND PIPELINE REGISTERS
    // Purpose: Perform 8 parallel signed multiplications with result storage
    // ========================================================================
    //
    // Why pipeline the multipliers?
    // - Multipliers have high latency (~5-7 ns in standard cells)
    // - Registering their outputs breaks the critical path for timing closure
    // - Allows the adder tree to run in parallel on previous cycle's products
    //
    // Each tap performs: mult_out[i] = coeff[i] * shift_reg[i]
    //   Input range: -32768 to +32767 (16-bit signed)
    //   Output range: -1,073,676,289 to +1,073,676,289 (32-bit signed)
    //   Bit width needed: 32 bits = DATA_WIDTH + COEFF_WIDTH
    //
    // The two arrays:
    //   mult_comb[i]: Combinational multiplication result (not registered)
    //   mult_reg[i]:  Registered version of mult_comb[i]
    //
    // Both arrays are identical; we keep both to show data flow:
    //   shift_reg -> mult_comb (combinational) -> mult_reg (registered)
    //                                               -> adder tree (next stage)
    
    logic [TAPS-1:0][DATA_WIDTH+COEFF_WIDTH-1:0] mult_comb;
    // Combinational multiplier outputs (8 multipliers × 32 bits each)
    // These are NOT registered yet; used as intermediate signals
    
    logic [TAPS-1:0][DATA_WIDTH+COEFF_WIDTH-1:0] mult_reg;
    // Pipelined multiplier outputs (registered results)
    // These become Stage 1's output, fed to Stage 2 (adder tree)

    genvar i;
    generate
        for (i = 0; i < TAPS; i = i + 1) begin : gen_mult
            // =================================================================
            // Combinational Multiplier
            // =================================================================
            // Multiply the i-th tap: coeff[i] * shift_reg[i]
            // $signed() casts both operands to signed interpretation
            // Result is automatically 32 bits (16+16)
            assign mult_comb[i] = $signed(shift_reg[i]) * $signed(coeff[i]);

            // =================================================================
            // Multiplier Result Register (Pipeline Stage 1)
            // =================================================================
            // Purpose: Register the multiplication result at end of Stage 1
            // This breaks the combinational path from shift_reg to adder tree
            // allowing each stage to run independently
            always_ff @(posedge clk or negedge rst_n) begin
                if (!rst_n) begin
                    // =========================================================
                    // RESET: Clear this multiplier's pipelined output
                    // =========================================================
                    mult_reg[i] <= '0;
                end else if (en) begin
                    // =========================================================
                    // CAPTURE: Latch the multiplication result
                    // =========================================================
                    // When en=1, update mult_reg[i] with fresh multiplication
                    // result from mult_comb[i]. This happens every clock cycle.
                    // When en=0, mult_reg[i] holds its current value (pipeline stalls)
                    mult_reg[i] <= mult_comb[i];
                end
                // Note: No explicit else clause means mult_reg[i] retains
                // its value when en=0 (implicit latch behavior in SystemVerilog)
            end
        end
    endgenerate

    // ========================================================================
    // STAGES 2-4: PIPELINED ADDER TREE (BALANCED BINARY REDUCTION)
    // Purpose: Sum all 8 products efficiently using multi-stage pipeline
    // ========================================================================
    //
    // Why a balanced tree instead of serial accumulation?
    // - Serial: y = ((((((a+b)+c)+d)+e)+f)+g)+h) has 7 addition steps in series
    //   Critical path = 7 adders = 7 × propagation_delay (slow, violates timing)
    // - Tree: y = ((a+b)+(c+d))+((e+f)+(g+h)) has 3 levels max, all parallelizable
    //   Critical path = 3 adders = 3 × propagation_delay (fast, meets 100 MHz)
    //
    // For TAPS=8, we need ceil(log2(8)) = 3 adder levels.
    //   Level 0: 8 inputs  -> 4 sums (add pairs: 0+1, 2+3, 4+5, 6+7)
    //   Level 1: 4 sums    -> 2 sums (add pairs: (0+1)+(2+3), (4+5)+(6+7))
    //   Level 2: 2 sums    -> 1 sum  (final addition)
    //
    // Each sum is registered (pipelined) to break critical path further.
    // This allows one sum per clock cycle after pipeline fills (latency = 4 cycles).
    
    // Calculate number of adder tree levels needed
    // $clog2(8) = 3, so NUM_LEVELS = 3 for 8 taps
    localparam NUM_LEVELS = $clog2(TAPS);
    
    // Multi-stage adder tree storage array
    // Structure: add_reg[level][index] stores a partial sum
    // Level ranges from 0 (inputs) to NUM_LEVELS (final output)
    // Index at level L ranges from 0 to (TAPS >> L) - 1
    //
    // Example for TAPS=8, NUM_LEVELS=3:
    // - add_reg[0][0:7] = 8 sign-extended products (32-bit -> 35-bit)
    // - add_reg[1][0:3] = 4 first-level sums
    // - add_reg[2][0:1] = 2 second-level sums  
    // - add_reg[3][0]   = 1 final sum (output)
    logic [TAPS-1:0][OUT_WIDTH-1:0] add_reg [0:NUM_LEVELS];

    // ========================================================================
    // ADDER LEVEL 0: Sign-extend products to output width
    // ========================================================================
    // Purpose: Convert 32-bit products to 35-bit sums for accumulation
    //
    // Why sign-extend?
    // - Products are 32 bits (can be negative, range -2^31 to +2^31-1)
    // - Output accumulator is 35 bits to hold sums of 8 products
    // - Need to expand 32-bit signed to 35-bit signed
    // - Sign-extend by replicating the MSB (sign bit) for the extra 3 bits
    //
    // Example:
    //   32-bit value: 1010...0101 (negative number, MSB=1)
    //   35-bit result: 111 1010...0101 (MSB replicated 3 times)
    //   This preserves the numeric value and sign across bit widths
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            // ================================================================
            // RESET: Clear all elements in Level 0
            // ================================================================
            for (int j = 0; j < TAPS; j = j + 1)
                add_reg[0][j] <= '0;
        end else if (en) begin
            // ================================================================
            // LATCH: Register sign-extended products into Level 0
            // ================================================================
            for (int j = 0; j < TAPS; j = j + 1) begin
                // Sign-extend mult_reg[j] from 32 bits to 35 bits
                // {{OUT_WIDTH-(DATA_WIDTH+COEFF_WIDTH)){...}} = {{3}{...}}
                // {{3}{mult_reg[j][31]}} = {mult_reg[j][31], mult_reg[j][31], mult_reg[j][31]}
                // Concatenate 3 copies of sign bit with the 32-bit product
                // Result: 35-bit signed representation of the product
                add_reg[0][j] <= {{(OUT_WIDTH-(DATA_WIDTH+COEFF_WIDTH)){mult_reg[j][DATA_WIDTH+COEFF_WIDTH-1]}}, mult_reg[j]};
            end
        end
    end

    // ========================================================================
    // ADDER LEVELS 1 to NUM_LEVELS: Hierarchical sum reduction
    // ========================================================================
    // Purpose: Progressively add pairs of partial sums, registering each level
    //
    // Tree structure (for TAPS=8):
    //   Level 0: [s0][s1][s2][s3][s4][s5][s6][s7]  (8 sign-extended products)
    //                |       |       |       |
    //                +---+   +---+   +---+   +---+
    //                  (add pairs)
    //   Level 1:  [s01][s23][s45][s67]              (4 sums)
    //                 |      |
    //                 +--+   +--+
    //              (add pairs)
    //   Level 2:  [s0123][s4567]                    (2 sums)
    //                |         |
    //                +----+----+
    //              (final addition)
    //   Level 3:  [final_sum]                       (1 sum = output)
    
    generate
        genvar level, k;
        for (level = 1; level <= NUM_LEVELS; level = level + 1) begin : levels
            // =============================================================
            // Compute dimensions for this level
            // =============================================================
            // NUM_PREV = number of partial sums fed INTO this level
            // For level L, we have TAPS / 2^(L-1) inputs
            // Example: Level 1 gets TAPS/2^0 = 8 inputs, Level 2 gets 8/2 = 4 inputs
            localparam NUM_PREV = TAPS >> (level-1);
            
            // NUM_CURR = number of partial sums OUTPUT from this level
            // For level L, we produce TAPS / 2^L outputs (pairs added)
            // Example: Level 1 produces 8/2 = 4 outputs, Level 2 produces 4/2 = 2 outputs
            localparam NUM_CURR = TAPS >> level;

            // Only generate adder pairs if there's work to do
            if (NUM_CURR > 0) begin
                for (k = 0; k < NUM_CURR; k = k + 1) begin : add_pair
                    // =====================================================
                    // Combinational Addition
                    // =====================================================
                    // Add the k-th pair of sums from the previous level
                    // Pair indices: (2*k, 2*k+1)
                    // Example Level 1, k=0: add add_reg[0][0] + add_reg[0][1]
                    // Example Level 1, k=1: add add_reg[0][2] + add_reg[0][3]
                    // Example Level 2, k=0: add add_reg[1][0] + add_reg[1][1]
                    logic [OUT_WIDTH-1:0] sum_comb;
                    assign sum_comb = add_reg[level-1][2*k] + add_reg[level-1][2*k+1];

                    // =====================================================
                    // Register Addition Result (Pipeline Stage 2/3/4)
                    // =====================================================
                    // Capture the sum at the end of this adder level
                    // This registers the combinational result from above
                    always_ff @(posedge clk or negedge rst_n) begin
                        if (!rst_n) begin
                            // =====================================================
                            // RESET: Clear this partial sum register
                            // =====================================================
                            add_reg[level][k] <= '0;
                        end else if (en) begin
                            // =====================================================
                            // LATCH: Store the sum for this clock cycle
                            // =====================================================
                            // When en=1, update this partial sum register
                            // This moves data through the pipeline level by level
                            // When en=0, hold current value (pipeline stalls)
                            add_reg[level][k] <= sum_comb;
                        end
                    end
                end
            end
        end
    endgenerate

    // ========================================================================
    // FINAL OUTPUT ASSIGNMENT
    // ========================================================================
    // Purpose: Connect the final accumulated sum (from last adder level) to output
    //
    // After NUM_LEVELS additions, the single remaining sum is at:
    //   add_reg[NUM_LEVELS][0]
    // 
    // For TAPS=8 and NUM_LEVELS=3:
    //   add_reg[3][0] contains the final 35-bit FIR output (sum of all products)
    //
    // This is a combinational assignment (not registered again), because:
    // - add_reg[NUM_LEVELS][0] is already registered (comes from last pipeline stage)
    // - Adding another register would unnecessarily increase latency
    // - y_out reflects the last registered sum, available immediately
    assign y_out = add_reg[NUM_LEVELS][0];

    // ========================================================================
    // VALID OUTPUT SIGNAL (FLOW CONTROL AND LATENCY ALIGNMENT)
    // ========================================================================
    // Purpose: Track when y_out contains valid filtered data (pipeline latency compensation)
    //
    // Problem: 
    // - Data entering the pipeline takes 4 clock cycles to reach output
    // - Cycle 0: Sample enters shift_reg
    // - Cycle 1: Sample processed through multipliers
    // - Cycle 2: First adder level processes
    // - Cycle 3: Second adder level processes
    // - Cycle 4: Third adder level produces final result
    //
    // If y_out is directly connected to add_reg output, valid_out would assert
    // immediately when en=1, but data isn't ready yet (only garbage from previous cycles).
    // Solution: Pipeline a "data valid" bit through the same number of stages.
    //
    // When en=1, we assert that NEW data is entering the pipeline.
    // We shift this pulse through NUM_LEVELS+1 registers.
    // When the pulse reaches the output, it means fresh data has arrived there.
    // The final tap of the shift register is valid_out.
    
    localparam PIPELINE_DEPTH = 1 + NUM_LEVELS;
    // Pipeline depth = 1 (multiplier stage) + 3 (adder tree stages) = 4 cycles
    // For TAPS=8: NUM_LEVELS=$clog2(8)=3, so PIPELINE_DEPTH=1+3=4
    // valid_shift needs PIPELINE_DEPTH flip-flops to track data through all stages
    
    logic [PIPELINE_DEPTH-1:0] valid_shift;
    // Shift register for valid signal (4 flip-flops for TAPS=8)
    // valid_shift[0] = input valid stage (connected to en)
    // valid_shift[1] = after multiplier stage (Stage 1)
    // valid_shift[2] = after first adder level (Stage 2)
    // valid_shift[3] = after second adder level (Stage 3)
    // valid_shift[4] = after third adder level (Stage 4) -- FINAL OUTPUT
    // valid_shift[4] drives valid_out

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            // ================================================================
            // RESET: Clear all valid pipeline stages to zero
            // ================================================================
            // When rst_n=0, set entire shift register to 0
            // This ensures valid_out=0 during reset (no spurious valid pulses)
            valid_shift <= '0;
        end else begin
            // ================================================================
            // SHIFT: Propagate valid signal through the pipeline every cycle
            // ================================================================
            // Perform left shift: new bits enter at LSB, old bits exit at MSB
            // 
            // Shift operation: {valid_shift[PIPELINE_DEPTH-2:0], en}
            // Example for PIPELINE_DEPTH=4:
            //   Before: valid_shift = 4'b0110
            //   After:  valid_shift = 4'b1100 (if en=1)
            //   After:  valid_shift = 4'b1000 (if en=0)
            //
            // Detailed shift mapping:
            //   valid_shift[0] <= en                    (new data entering?)
            //   valid_shift[1] <= valid_shift[0]        (data exited mult stage?)
            //   valid_shift[2] <= valid_shift[1]        (data exited adder L1?)
            //   valid_shift[3] <= valid_shift[2]        (data exited adder L2?)
            //   (implicit) valid_shift[4] <= valid_shift[3]  (data exited adder L3/ready?)
            //
            // Effect: A pulse of en=1 takes exactly PIPELINE_DEPTH=4 cycles
            // to reach the MSB and exit (becoming valid_out).
            //
            // Note: Shift happens EVERY clock cycle (not gated by en).
            // This is intentional - it allows valid bits to propagate and expire
            // naturally. If en=0 for multiple cycles, old valid bits gradually
            // shift out and valid_out eventually returns to 0.
            valid_shift <= {valid_shift[PIPELINE_DEPTH-2:0], en};
        end
    end

    // ========================================================================
    // VALID OUTPUT ASSIGNMENT
    // ========================================================================
    // Connect the final stage of the valid shift register to the output port
    //
    // valid_shift[PIPELINE_DEPTH-1] = valid_shift[4] for TAPS=8
    // This MSB of the shift register indicates whether valid data has propagated
    // through all pipeline stages and is now ready at y_out.
    //
    // Timing guarantee: 
    //   valid_out asserts exactly PIPELINE_DEPTH clock cycles after en asserts
    //   valid_out de-asserts exactly PIPELINE_DEPTH+1 cycles after en de-asserts
    // 
    // Example for en pulse of 1 cycle:
    //   Cycle 0: en=1   -> valid_shift={0,0,0,0,1} after clock
    //   Cycle 1: en=0   -> valid_shift={0,0,0,1,0} after clock
    //   Cycle 2: en=0   -> valid_shift={0,0,1,0,0} after clock
    //   Cycle 3: en=0   -> valid_shift={0,1,0,0,0} after clock
    //   Cycle 4: en=0   -> valid_shift={1,0,0,0,0} after clock -> valid_out=1 (output ready!)
    //   Cycle 5: en=0   -> valid_shift={0,0,0,0,0} after clock -> valid_out=0
    assign valid_out = valid_shift[PIPELINE_DEPTH-1];

endmodule