#!/usr/bin/env python3
"""
uart_peg_host.py  —  Host-side controller for peg_1x via USB-UART

Usage:
    python uart_peg_host.py /dev/ttyUSB0          # Linux
    python uart_peg_host.py COM3                   # Windows
    python uart_peg_host.py /dev/ttyUSB0 115200   # explicit baud

Requirements:
    pip install pyserial

Hardware setup:
    - FPGA running uart_peg_top at 100 MHz with BAUD_RATE=115200
    - USB-UART adapter: TX→rx, RX←tx, GND→GND
    - rst_n must be high before running (toggle power or reset button)

Protocol recap (3 bytes in, 2 bytes out per DUT cycle):
    B0[7]=en  [6]=move_en  [5]=psum_shift_en  [4]=psum_clr
    B0[3]=w_ld_en  [2:1]=direction  [0]=0
    B1[7:2]=h_in0[5:0]  B1[1:0]=v_in0[5:4]
    B2[7:4]=v_in0[3:0]  B2[3:2]=w_in1  B2[1:0]=w_in0
    Response: B0[4:0]=psum_out0[12:8]  B1=psum_out0[7:0]
"""

import sys
import time
import serial

# ── Bit-field helpers ──────────────────────────────────────────
def pack_b0(en=0, move_en=0, psum_shift_en=0, psum_clr=0,
            w_ld_en=0, direction=0b10):
    return (((en          & 1) << 7) |
            ((move_en     & 1) << 6) |
            ((psum_shift_en & 1) << 5) |
            ((psum_clr    & 1) << 4) |
            ((w_ld_en     & 1) << 3) |
            ((direction   & 3) << 1))

def pack_b1(h_in0=0, v_in0=0):
    return ((h_in0 & 0x3F) << 2) | ((v_in0 >> 4) & 0x3)

def pack_b2(v_in0=0, w_in1=0, w_in0=0):
    return ((v_in0 & 0xF) << 4) | ((w_in1 & 0x3) << 2) | (w_in0 & 0x3)

def sign13(raw):
    """Sign-extend a 13-bit unsigned integer to a Python int."""
    raw &= 0x1FFF
    return raw - 0x2000 if (raw & 0x1000) else raw


# ── Controller class ───────────────────────────────────────────
class PegController:
    """
    Each public method corresponds to one or more DUT clock cycles.

    Weight values are 2-bit 2's complement:
        +1 = 1   (0b01)
        -1 = -1  (0b11 after masking; pass Python int -1 directly)
        -2 = -2  (0b10)
         0 = 0

    Direction encodings (same as peg_1x):
        0b10 = h-zigzag (default, required for psum drain)
        0b01 = v-zigzag
        0b11 = circular shift
    """

    def __init__(self, port, baud=115_200, timeout=2.0):
        self.ser = serial.Serial(port, baudrate=baud, timeout=timeout)
        time.sleep(0.05)          # let USB-UART settle
        self.ser.reset_input_buffer()
        self.ser.reset_output_buffer()

    def close(self):
        self.ser.close()

    # ── Single transaction ────────────────────────────────────
    def cycle(self, b0, b1=0, b2=0):
        """
        Send one 3-byte packet, return psum_out0 as signed int.
        This is the atomic unit — one DUT clock cycle worth of inputs.
        """
        self.ser.write(bytes([b0 & 0xFF, b1 & 0xFF, b2 & 0xFF]))
        resp = self.ser.read(2)
        if len(resp) < 2:
            raise TimeoutError(
                f"FPGA response timeout (got {len(resp)} of 2 bytes). "
                "Check wiring and that the FPGA is running."
            )
        return sign13(((resp[0] & 0x1F) << 8) | resp[1])

    # ── High-level helpers (mirror testbench tasks) ───────────
    def idle(self, direction=0b10):
        """One idle cycle — all control signals low."""
        return self.cycle(pack_b0(direction=direction))

    def clear_psums(self):
        """
        Assert psum_clr=1 and en=1 for exactly one DUT cycle.
        Wrapper auto-clears both after APPLY.
        """
        return self.cycle(pack_b0(en=1, psum_clr=1))

    def load_weights(self, w0, w1, direction=0b10):
        """
        Load weights into all PEs.
        w_ld_en=1 for 1 cycle, then 2 idle cycles for w_reg pipeline.

        w0, w1: weight for col-0 and col-1 respectively.
                Pass Python integers; masking handles 2's complement.
        """
        self.cycle(pack_b0(w_ld_en=1, direction=direction),
                   0,
                   pack_b2(w_in1=w1, w_in0=w0))
        self.idle(direction)
        self.idle(direction)

    def stream_h(self, acts, extra_drain=6):
        """
        Stream activations through h_in0 (h-zigzag, direction=0b10).
        en=1, move_en=1 for each act and for extra_drain flush cycles.

        acts: list of 6-bit unsigned activation values
        Returns list of psum_out0 readings (typically all 0 except drain).
        """
        results = []
        b0_active = pack_b0(en=1, move_en=1, direction=0b10)
        for a in acts:
            results.append(self.cycle(b0_active, pack_b1(h_in0=a)))
        for _ in range(extra_drain):
            results.append(self.cycle(b0_active))
        return results

    def stream_v(self, acts, extra_drain=6):
        """
        Stream activations through v_in0 (v-zigzag, direction=0b01).
        en=1, move_en=1 for each act and flush cycles.
        """
        results = []
        b0_active = pack_b0(en=1, move_en=1, direction=0b01)
        for a in acts:
            results.append(self.cycle(b0_active,
                                      pack_b1(v_in0=a),
                                      pack_b2(v_in0=a)))
        for _ in range(extra_drain):
            results.append(self.cycle(b0_active))
        return results

    def drain_psum(self):
        """
        Assert psum_shift_en=1, move_en=1, direction=h-zigzag, en=0.
        Returns signed psum_out0 (PE[1][0] accumulated sum).

        This must be called with direction=h-zigzag to get a valid result;
        see TC8 for what happens with the wrong direction.
        """
        return self.cycle(pack_b0(move_en=1, psum_shift_en=1, direction=0b10))


# ── Test suite (mirrors tb_peg_1x / tb_uart_peg_top) ──────────
def run_tests(ctrl):
    pass_cnt = 0
    fail_cnt = 0

    def check(tag, got, exp):
        nonlocal pass_cnt, fail_cnt
        if got == exp:
            print(f"  PASS  {tag:<55}  got={got:6d}")
            pass_cnt += 1
        else:
            print(f"  FAIL  {tag:<55}  expected={exp:6d}  got={got:6d}")
            fail_cnt += 1

    print()
    print("=" * 60)
    print("  peg_1x Hardware Verification via UART")
    print("=" * 60)

    # ── TC1 : Weight load — psum must be 0 (no activations) ──
    print("\n── TC1: Weight load chain ─────────────────────────────")
    ctrl.clear_psums()
    ctrl.load_weights(1, 1)
    val = ctrl.drain_psum()
    check("TC1: psum=0 after weight load only", val, 0)

    # ── TC2 : H-zigzag, w=+1, acts=[5,7] → psum=12 ───────────
    print("\n── TC2: H-zigzag computation ───────────────────────────")
    ctrl.clear_psums()
    ctrl.load_weights(1, 1)
    ctrl.stream_h([5, 7], extra_drain=6)
    val = ctrl.drain_psum()
    check("TC2: PE[1][0] psum (h-zigzag, w=+1, acts=[5,7])", val, 12)

    # ── TC3 : V-zigzag, w=+1, acts=[3,4] → psum=7 ────────────
    print("\n── TC3: V-zigzag computation ───────────────────────────")
    ctrl.clear_psums()
    ctrl.load_weights(1, 1, direction=0b01)
    ctrl.stream_v([3, 4], extra_drain=6)
    val = ctrl.drain_psum()
    check("TC3: PE[1][0] psum (v-zigzag, w=+1, acts=[3,4])", val, 7)

    # ── TC4 : Circular shift — boundary ignored → psum=0 ──────
    print("\n── TC4: Circular shift (boundary inputs ignored) ───────")
    ctrl.clear_psums()
    ctrl.load_weights(1, 1, direction=0b11)
    b0_circ = pack_b0(en=1, move_en=1, direction=0b11)
    for _ in range(8):
        ctrl.cycle(b0_circ,
                   pack_b1(h_in0=15, v_in0=15),
                   pack_b2(v_in0=15))
    val = ctrl.drain_psum()
    check("TC4: psum=0 in circular mode (boundary ignored)", val, 0)

    # ── TC5 : Negative weight, w=-1, acts=[2,4] → psum=-6 ─────
    print("\n── TC5: Negative weight MAC ────────────────────────────")
    ctrl.clear_psums()
    ctrl.load_weights(-1, -1)   # -1 = 0b11 in 2-bit 2's complement
    ctrl.stream_h([2, 4], extra_drain=6)
    val = ctrl.drain_psum()
    check("TC5: PE[1][0] psum (w=-1, acts=[2,4])", val, -6)

    # ── TC6 : psum_clr between back-to-back passes ─────────────
    print("\n── TC6: psum_clr between passes ────────────────────────")
    ctrl.clear_psums()
    ctrl.load_weights(1, 1)
    ctrl.stream_h([5, 7], extra_drain=6)
    val = ctrl.drain_psum()
    check("TC6a: psum after pass1 = 12", val, 12)

    ctrl.clear_psums()
    ctrl.stream_h([5, 7], extra_drain=6)
    val = ctrl.drain_psum()
    check("TC6b: psum after clear+pass2 = 12 (not 24)", val, 12)

    # ── TC7 : Single activation ────────────────────────────────
    print("\n── TC7: Single activation drain ────────────────────────")
    ctrl.clear_psums()
    ctrl.load_weights(1, 1)
    ctrl.stream_h([10], extra_drain=6)
    val = ctrl.drain_psum()
    check("TC7: psum_out0 (act=10, w=1)", val, 10)

    # ── TC8 : Wrong direction on drain → psum_out0 = 0 ────────
    print("\n── TC8: Wrong direction on drain ───────────────────────")
    ctrl.clear_psums()
    ctrl.load_weights(1, 1)
    ctrl.stream_h([5, 7], extra_drain=6)
    # circular direction: PE[1][0] dst=to_right, not to_left
    val = ctrl.cycle(pack_b0(move_en=1, psum_shift_en=1, direction=0b11))
    check("TC8: psum_out0=0 with direction=circular on drain", val, 0)

    # ── TC9 : Accumulation across two streams ──────────────────
    print("\n── TC9: Accumulation across two streams ────────────────")
    ctrl.clear_psums()
    ctrl.load_weights(1, 1)
    ctrl.stream_h([3, 3], extra_drain=6)
    ctrl.stream_h([2, 2], extra_drain=6)
    val = ctrl.drain_psum()
    check("TC9: accumulated psum over 2 streams (3+3+2+2=10)", val, 10)

    # ── Summary ────────────────────────────────────────────────
    print()
    print("=" * 60)
    print(f"  Results: {pass_cnt} PASS  /  {fail_cnt} FAIL  /  {pass_cnt+fail_cnt} TOTAL")
    print("=" * 60)
    if fail_cnt == 0:
        print("  ALL CHECKS PASSED\n")
    else:
        print("  FAILURES DETECTED\n")

    return fail_cnt == 0


# ── Interactive REPL for manual exploration ────────────────────
def repl(ctrl):
    """
    Simple command loop for manual testing.

    Commands:
        reset               clear psums
        w <w0> <w1>         load weights (e.g. w 1 -1)
        h <a1> [a2 ...]     stream h-zigzag activations
        v <a1> [a2 ...]     stream v-zigzag activations
        drain               read and print psum_out0
        idle [n]            send n idle cycles (default 1)
        raw <b0> <b1> <b2>  send raw packet (hex or decimal)
        quit / exit
    """
    print("\nEntering REPL.  Type 'help' for command list, 'quit' to exit.\n")
    while True:
        try:
            line = input("peg> ").strip()
        except (EOFError, KeyboardInterrupt):
            break
        if not line:
            continue
        parts = line.split()
        cmd = parts[0].lower()
        try:
            if cmd in ("quit", "exit", "q"):
                break
            elif cmd == "help":
                print(__doc__ if hasattr(repl, '__doc__') else "")
                print(repl.__doc__)
            elif cmd == "reset":
                ctrl.clear_psums()
                print("psums cleared")
            elif cmd == "w":
                w0, w1 = int(parts[1]), int(parts[2])
                ctrl.load_weights(w0, w1)
                print(f"weights loaded: w0={w0} w1={w1}")
            elif cmd == "h":
                acts = [int(x) for x in parts[1:]]
                ctrl.stream_h(acts)
                print(f"streamed h: {acts}")
            elif cmd == "v":
                acts = [int(x) for x in parts[1:]]
                ctrl.stream_v(acts)
                print(f"streamed v: {acts}")
            elif cmd == "drain":
                val = ctrl.drain_psum()
                print(f"psum_out0 = {val}  (0x{val & 0x1FFF:04X})")
            elif cmd == "idle":
                n = int(parts[1]) if len(parts) > 1 else 1
                for _ in range(n):
                    ctrl.idle()
                print(f"{n} idle cycle(s) sent")
            elif cmd == "raw":
                b0 = int(parts[1], 0)
                b1 = int(parts[2], 0) if len(parts) > 2 else 0
                b2 = int(parts[3], 0) if len(parts) > 3 else 0
                val = ctrl.cycle(b0, b1, b2)
                print(f"psum_out0 = {val}  (0x{val & 0x1FFF:04X})")
            else:
                print(f"Unknown command: {cmd}")
        except (IndexError, ValueError) as e:
            print(f"Error: {e}")
        except TimeoutError as e:
            print(f"Hardware timeout: {e}")


# ── Entry point ────────────────────────────────────────────────
if __name__ == "__main__":
    import argparse

    parser = argparse.ArgumentParser(
        description="peg_1x UART host controller"
    )
    parser.add_argument("port",
                        help="Serial port (e.g. /dev/ttyUSB0 or COM3)")
    parser.add_argument("baud", nargs="?", type=int, default=115_200,
                        help="Baud rate (default: 115200)")
    parser.add_argument("--repl", action="store_true",
                        help="Drop into interactive REPL after tests")
    parser.add_argument("--repl-only", action="store_true",
                        help="Skip tests, go straight to REPL")
    args = parser.parse_args()

    print(f"Opening {args.port} @ {args.baud} baud …")
    try:
        ctrl = PegController(args.port, args.baud)
    except serial.SerialException as e:
        print(f"Cannot open port: {e}")
        sys.exit(1)

    ok = True
    try:
        if not args.repl_only:
            ok = run_tests(ctrl)
        if args.repl or args.repl_only:
            repl(ctrl)
    except KeyboardInterrupt:
        print("\nInterrupted.")
    finally:
        ctrl.close()

    sys.exit(0 if ok else 1)
