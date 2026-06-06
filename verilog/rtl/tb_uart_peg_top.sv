// ============================================================
//  tb_uart_peg_top.sv — Icarus Verilog / QuestaSim testbench
//
//  Compatibility notes vs. original:
//    - signed'() replaced with $signed()
//    - automatic logic in begin/end blocks hoisted to module scope
//    - dynamic array task args replaced with per-activation tasks
//    - fork/join used so RX thread is armed before TX starts
//
//  Compile & run (Icarus):
//    iverilog -g2012 -o sim pe_update.sv peg_1x.sv uart_peg_top.sv tb_uart_peg_top.sv
//    vvp sim
//
//  Compile & run (QuestaSim):
//    vlog pe_update.sv peg_1x.sv uart_peg_top.sv tb_uart_peg_top.sv
//    vsim -c tb_uart_peg_top -do "run -all; quit"
// ============================================================

`timescale 1ns/1ps

module tb_uart_peg_top;

    // ── Parameters ────────────────────────────────────────────────
    localparam integer CLK_FREQ     = 100_000_000;
    localparam integer BAUD_RATE_TB = 1_000_000;
    localparam integer DATA_W       = 6;
    localparam integer WEIGHT_W     = 2;
    localparam integer ACC_W        = 13;
    localparam integer COLS         = 2;

    localparam real CLK_HALF = 5.0;
    localparam real BIT_NS   = 1.0e9 / BAUD_RATE_TB;

    // ── DUT ports ─────────────────────────────────────────────────
    logic clk, rst_n, rx, tx;

    uart_peg_top #(
        .CLK_FREQ  (CLK_FREQ),
        .BAUD_RATE (BAUD_RATE_TB),
        .DATA_W    (DATA_W),
        .WEIGHT_W  (WEIGHT_W),
        .ACC_W     (ACC_W),
        .COLS      (COLS)
    ) dut (
        .clk(clk), .rst_n(rst_n), .rx(rx), .tx(tx)
    );

    // ── Clock ──────────────────────────────────────────────────────
    initial clk = 0;
    always #(CLK_HALF) clk = ~clk;

    // ── Result tracking ────────────────────────────────────────────
    integer pass_cnt = 0, fail_cnt = 0;

    // ── Module-level test variables (used sequentially) ───────────
    // Hoisted from begin/end blocks to satisfy Icarus Verilog.
    logic [ACC_W-1:0]  tb_got;

    // ── Check task ─────────────────────────────────────────────────
    task automatic check(
        input string            tag,
        input logic [ACC_W-1:0] got,
        input logic [ACC_W-1:0] exp
    );
        if (got === exp) begin
            $display("  PASS  [%0t] %s  got=%0d", $time, tag, $signed(got));
            pass_cnt = pass_cnt + 1;
        end else begin
            $display("  FAIL  [%0t] %s  exp=%0d  got=%0d",
                     $time, tag, $signed(exp), $signed(got));
            fail_cnt = fail_cnt + 1;
        end
    endtask

    // ── Low-level UART ─────────────────────────────────────────────
    task automatic uart_send_byte(input logic [7:0] b);
        integer i;
        rx = 1'b0; #(BIT_NS);
        for (i = 0; i < 8; i = i+1) begin rx = b[i]; #(BIT_NS); end
        rx = 1'b1; #(BIT_NS);
    endtask

    task automatic uart_recv_byte(output logic [7:0] b);
        integer i;
        @(negedge tx);
        #(BIT_NS * 1.5);
        for (i = 0; i < 8; i = i+1) begin b[i] = tx; #(BIT_NS); end
    endtask

    // ── Protocol core (fork/join for concurrent TX+RX) ─────────────
    task automatic txn(
        input  logic [7:0]       b0, b1, b2,
        output logic [ACC_W-1:0] psum
    );
        logic [7:0] hi, lo;
        fork
            begin
                uart_send_byte(b0);
                uart_send_byte(b1);
                uart_send_byte(b2);
            end
            begin
                uart_recv_byte(hi);
                uart_recv_byte(lo);
            end
        join
        psum = {hi[4:0], lo};
    endtask

    // ── Packet encode functions ────────────────────────────────────
    function automatic logic [7:0] b0_enc(
        input logic en, men, psen, pclr, wlen,
        input logic [1:0] dir
    );
        return {en, men, psen, pclr, wlen, dir, 1'b0};
    endfunction

    function automatic logic [7:0] b1_enc(
        input logic [DATA_W-1:0] hin, vin
    );
        return {hin[5:0], vin[5:4]};
    endfunction

    function automatic logic [7:0] b2_enc(
        input logic [DATA_W-1:0]   vin,
        input logic [WEIGHT_W-1:0] w1, w0
    );
        return {vin[3:0], w1, w0};
    endfunction

    // ── High-level sequences ───────────────────────────────────────
    task automatic idle_cycle(input logic [1:0] dir);
        logic [ACC_W-1:0] dummy;
        txn(b0_enc(0,0,0,0,0,dir), 8'h00, 8'h00, dummy);
    endtask

    task automatic do_reset();
        rst_n = 0; rx = 1;
        repeat(5) @(posedge clk);
        @(negedge clk); rst_n = 1;
        repeat(3) @(posedge clk);
    endtask

    task automatic clear_psums();
        logic [ACC_W-1:0] dummy;
        txn(b0_enc(1,0,0,1,0,2'b10), 8'h00, 8'h00, dummy);
    endtask

    task automatic load_weights(
        input logic [WEIGHT_W-1:0] w0, w1,
        input logic [1:0]          dir
    );
        logic [ACC_W-1:0] dummy;
        // Cycle 1: w_ld_en=1 — PE[0][*].w_buffer loads from w_in[*].
        // After this NBA, w_chain[1][*] = PE[0][*].w_out = w0/w1 (stable wire).
        // Cycle 2: w_ld_en=1 again — PE[1][*].w_buffer now sees the correct
        // w_chain[1][*] value and loads it.  (One w_ld_en pulse per row.)
        txn(b0_enc(0,0,0,0,1,dir), 8'h00, b2_enc('0, w1, w0), dummy);
        txn(b0_enc(0,0,0,0,1,dir), 8'h00, b2_enc('0, w1, w0), dummy);
        idle_cycle(dir);  // wait for w_reg pipeline (2 cycle delay after w_buffer)
        idle_cycle(dir);
    endtask

    // One activation sent via h-zigzag (en=1, move_en=1).
    task automatic h_act(input logic [DATA_W-1:0] act);
        logic [ACC_W-1:0] dummy;
        txn(b0_enc(1,1,0,0,0,2'b10), b1_enc(act, '0), 8'h00, dummy);
    endtask

    // One activation sent via v-zigzag (en=1, move_en=1).
    task automatic v_act(input logic [DATA_W-1:0] act);
        logic [ACC_W-1:0] dummy;
        txn(b0_enc(1,1,0,0,0,2'b01), b1_enc('0, act), b2_enc(act, '0, '0), dummy);
    endtask

    // Flush pipeline: n cycles with en=1, move_en=1, act=0.
    task automatic drain_h_pipe(input integer n);
        logic [ACC_W-1:0] dummy;
        integer i;
        for (i = 0; i < n; i = i+1)
            txn(b0_enc(1,1,0,0,0,2'b10), 8'h00, 8'h00, dummy);
    endtask

    task automatic drain_v_pipe(input integer n);
        logic [ACC_W-1:0] dummy;
        integer i;
        for (i = 0; i < n; i = i+1)
            txn(b0_enc(1,1,0,0,0,2'b01), 8'h00, 8'h00, dummy);
    endtask

    task automatic drain_psum(output logic [ACC_W-1:0] val);
        txn(b0_enc(0,1,1,0,0,2'b10), 8'h00, 8'h00, val);
    endtask

    // ── Main test sequence ─────────────────────────────────────────
    initial begin
        $display("\n========================================================");
        $display(" tb_uart_peg_top — UART wrapper verification");
        $display(" Baud: %0d  CLK: %0d MHz", BAUD_RATE_TB, CLK_FREQ/1000000);
        $display("========================================================\n");

        do_reset();

        // ══════════════════════════════════════════════════════
        // TC1: Weight load — psum must remain 0
        // ══════════════════════════════════════════════════════
        $display("── TC1: Weight load chain ─────────────────────────────");
        clear_psums();
        load_weights(2'b01, 2'b01, 2'b10);
        drain_psum(tb_got);
        check("TC1: psum=0 after weight load only", tb_got, 13'd0);

        // ══════════════════════════════════════════════════════
        // TC2: H-zigzag, w=+1, acts=[5,7] → psum=12
        // ══════════════════════════════════════════════════════
        $display("\n── TC2: H-zigzag computation ──────────────────────────");
        do_reset();
        clear_psums();
        load_weights(2'b01, 2'b01, 2'b10);
        h_act(6'd5); h_act(6'd7);
        drain_h_pipe(6);
        drain_psum(tb_got);
        check("TC2: PE[1][0] psum (h-zigzag, w=+1, acts=[5,7])", tb_got, 13'd12);

        // ══════════════════════════════════════════════════════
        // TC3: V-zigzag, w=+1, acts=[3,4] → psum=7
        // ══════════════════════════════════════════════════════
        $display("\n── TC3: V-zigzag computation ──────────────────────────");
        do_reset();
        clear_psums();
        load_weights(2'b01, 2'b01, 2'b01);
        v_act(6'd3); v_act(6'd4);
        drain_v_pipe(6);
        drain_psum(tb_got);
        check("TC3: PE[1][0] psum (v-zigzag, w=+1, acts=[3,4])", tb_got, 13'd7);

        // ══════════════════════════════════════════════════════
        // TC4: Circular shift — boundary inputs ignored → psum=0
        // ══════════════════════════════════════════════════════
        $display("\n── TC4: Circular shift (boundary ignored) ─────────────");
        do_reset();
        clear_psums();
        load_weights(2'b01, 2'b01, 2'b11);
        begin : tc4_block
            logic [ACC_W-1:0] dummy;
            integer k;
            for (k = 0; k < 8; k = k+1)
                txn(b0_enc(1,1,0,0,0,2'b11),
                    b1_enc(6'd15, 6'd15),
                    b2_enc(6'd15, '0, '0), dummy);
        end
        drain_psum(tb_got);
        check("TC4: psum=0 in circular mode (boundary ignored)", tb_got, 13'd0);

        // ══════════════════════════════════════════════════════
        // TC5: Negative weight, w=-1 (2'b11), acts=[2,4] → psum=-6
        // ══════════════════════════════════════════════════════
        $display("\n── TC5: Negative weight MAC ────────────────────────────");
        do_reset();
        clear_psums();
        load_weights(2'b11, 2'b11, 2'b10);
        h_act(6'd2); h_act(6'd4);
        drain_h_pipe(6);
        drain_psum(tb_got);
        check("TC5: PE[1][0] psum (w=-1, acts=[2,4])", tb_got, 13'h1FFA); // -6 = 13'b1_1111_1111_1010

        // ══════════════════════════════════════════════════════
        // TC6: psum_clr between back-to-back passes
        // ══════════════════════════════════════════════════════
        $display("\n── TC6: psum_clr between passes ───────────────────────");
        do_reset();
        clear_psums();
        load_weights(2'b01, 2'b01, 2'b10);
        h_act(6'd5); h_act(6'd7); drain_h_pipe(6);
        drain_psum(tb_got);
        check("TC6a: psum after pass1 = 12", tb_got, 13'd12);

        clear_psums();
        h_act(6'd5); h_act(6'd7); drain_h_pipe(6);
        drain_psum(tb_got);
        check("TC6b: psum after clear+pass2 = 12 (not 24)", tb_got, 13'd12);

        // ══════════════════════════════════════════════════════
        // TC7: Single activation → psum=10
        // ══════════════════════════════════════════════════════
        $display("\n── TC7: Single activation drain ────────────────────────");
        do_reset();
        clear_psums();
        load_weights(2'b01, 2'b01, 2'b10);
        h_act(6'd10);
        drain_h_pipe(6);
        drain_psum(tb_got);
        check("TC7: psum_out0 (act=10, w=1)", tb_got, 13'd10);

        // ══════════════════════════════════════════════════════
        // TC8: Wrong direction on drain → psum_out0 = 0
        // ══════════════════════════════════════════════════════
        $display("\n── TC8: Wrong direction on drain ───────────────────────");
        do_reset();
        clear_psums();
        load_weights(2'b01, 2'b01, 2'b10);
        h_act(6'd5); h_act(6'd7); drain_h_pipe(6);
        txn(b0_enc(0,1,1,0,0,2'b11), 8'h00, 8'h00, tb_got);
        check("TC8: psum_out0=0 with direction=circular on drain", tb_got, 13'd0);

        // ══════════════════════════════════════════════════════
        // TC9: Accumulation across two streams → psum=10
        // ══════════════════════════════════════════════════════
        $display("\n── TC9: Accumulation across two streams ───────────────");
        do_reset();
        clear_psums();
        load_weights(2'b01, 2'b01, 2'b10);
        h_act(6'd3); h_act(6'd3); drain_h_pipe(6);
        h_act(6'd2); h_act(6'd2); drain_h_pipe(6);
        drain_psum(tb_got);
        check("TC9: accumulated psum (3+3+2+2=10)", tb_got, 13'd10);

        // ── Summary ───────────────────────────────────────────
        $display("\n========================================================");
        $display(" Results: %0d PASS  /  %0d FAIL  /  %0d TOTAL",
                 pass_cnt, fail_cnt, pass_cnt+fail_cnt);
        $display("========================================================\n");
        if (fail_cnt == 0) $display("  ALL CHECKS PASSED\n");
        else               $display("  FAILURES DETECTED — check waveform\n");
        $finish;
    end

    // ── Waveform dump ──────────────────────────────────────────────
    initial begin
        $dumpfile("tb_uart_peg_top.vcd");
        $dumpvars(0, tb_uart_peg_top);
    end

    // ── Timeout ────────────────────────────────────────────────────
    initial begin
        #500_000_000;
        $display("TIMEOUT");
        $finish;
    end

endmodule
