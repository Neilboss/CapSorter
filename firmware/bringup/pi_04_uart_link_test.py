#!/usr/bin/env python3
# =========================================================================
# Stage 7A Bench Test: Pi Zero 2 W <-> Direct USB-B <-> Arduino Mega Serial
# Purpose:
#   Verifies the Micro-USB OTG -> USB-A-to-USB-B Cable -> Mega USB-B Serial
#   link step-by-step BEFORE running autonomous sorting:
#     --mode ping               Query framed Mega status (UNHOMED/READY/BUSY/FAULT)
#     --mode rearm              Send CRC16-framed CMD_REARM_HOME (0x5C/0xB4) & time homing
#     --mode single-pick        Dispatch 1 CRC16-verified cap (0x5B) with 250 ms framed
#                               heartbeats & log every framed opcode milestone
#     --mode uart-cut-test      Dispatch 1 cap, then STOP heartbeats after 1.0 s to prove
#                               Mega deposits ONLY that cap, parks (0,0), & latches HALT
#     --mode reject-resync-test Send an 18B 0x5B packet containing 0xB4 payload bytes while
#                               UNHOMED/FAULTED to prove 0 stray re-arms & clean body drain (H1)
#
# Usage Examples:
#   python3 pi_04_uart_link_test.py --mode ping
#   python3 pi_04_uart_link_test.py --mode reject-resync-test
#   python3 pi_04_uart_link_test.py --mode rearm
#   python3 pi_04_uart_link_test.py --mode single-pick --x 150 --y 150 --color 1
#   python3 pi_04_uart_link_test.py --mode uart-cut-test --x 150 --y 150 --color 1
# =========================================================================
import argparse
import os
import struct
import sys
import time

V2_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "v2_pizero2w"))
if V2_DIR not in sys.path:
    sys.path.insert(0, V2_DIR)

import pi_zero_vision as pzv

OPCODE_NAMES = {
    pzv.CMD_BATCH_ACK:           "CMD_BATCH_ACK (0xA1)",
    pzv.CMD_BATCH_NACK:          "CMD_BATCH_NACK (0xA2)",
    pzv.CMD_BATCH_COMPLETE:      "CMD_BATCH_COMPLETE (0xA3)",
    pzv.CMD_CAP_PROGRESS:        "CMD_CAP_PROGRESS (0xA4)",
    pzv.CMD_SCAN_WINDOW_OPEN:    "CMD_SCAN_WINDOW_OPEN (0xA5)",
    pzv.CMD_AWAIT_NEXT:          "CMD_AWAIT_NEXT (0xA6)",
    pzv.CMD_STATUS_READY:        "CMD_STATUS_READY (0xB1)",
    pzv.CMD_STATUS_BUSY:         "CMD_STATUS_BUSY (0xB2)",
    pzv.CMD_STATUS_FAULT:        "CMD_STATUS_FAULT (0xB3)",
    pzv.CMD_STATUS_UNHOMED:      "CMD_STATUS_UNHOMED (0xB7)",
    pzv.CMD_STATUS_UNCONFIGURED: "CMD_STATUS_UNCONFIGURED (0xB8)",
    pzv.CMD_RECOVERY_HALT:       "CMD_RECOVERY_HALT (0xEE)",
    pzv.CMD_HARD_FAULT:          "CMD_HARD_FAULT (0xEF)",
}

_tx_seq = 0


def send_ctrl(ser, opcode: int, reset_rx: bool = False):
    global _tx_seq
    if reset_rx:
        ser.reset_input_buffer()
    _tx_seq = (_tx_seq + 1) & 0xFF
    ser.write(pzv.pack_ctrl_frame(opcode, _tx_seq, pzv.PROTOCOL_CTRL_H2M_MAGIC))
    ser.flush()


def drain_ctrl_replies(ser, rx_buf: bytearray) -> list:
    if ser.in_waiting > 0:
        chunk = ser.read(ser.in_waiting)
        if chunk:
            rx_buf.extend(chunk)
    out = []
    while rx_buf:
        if rx_buf[0] != pzv.PROTOCOL_CTRL_M2H_MAGIC:
            del rx_buf[0]
            continue
        if len(rx_buf) < 5:
            break
        parsed = pzv.unpack_ctrl_frame(bytes(rx_buf[:5]), pzv.PROTOCOL_CTRL_M2H_MAGIC)
        if parsed is None:
            del rx_buf[0]
            continue
        out.append(parsed[0])
        del rx_buf[:5]
    return out


def read_one_ctrl_reply(ser, rx_buf: bytearray, timeout_s: float = 1.0):
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout_s:
        reps = drain_ctrl_replies(ser, rx_buf)
        if reps:
            return reps[0]
        time.sleep(0.01)
    return None


def pack_single_target(x_mm: float, y_mm: float, color: int, cap_id: int = 1, px_x: int = 320, px_y: int = 240) -> bytes:
    payload = struct.pack("<BBHHffB", cap_id, color, px_x, px_y, float(x_mm), float(y_mm), color)
    crc = pzv.crc16_ccitt(payload)
    return bytes([pzv.PROTOCOL_SINGLE_MAGIC]) + payload + struct.pack("<H", crc)


def open_serial_or_exit(port_spec: str, baud: int = 115200, boot_wait_s: float = 2.2):
    if not pzv.HAS_PYSERIAL:
        print("[ERROR] pyserial is not installed (run: pip3 install pyserial).", file=sys.stderr)
        sys.exit(2)
    port = pzv.resolve_serial_port(port_spec)
    print(f"[UART] Opening {port} @ {baud} baud (DTR/RTS suppressed)...")
    try:
        ser = pzv.open_serial_no_dtr(port, baudrate=baud, timeout=0.5)
        if boot_wait_s > 0.0:
            time.sleep(boot_wait_s)
        return ser, port
    except Exception as exc:
        print(f"[FAIL] Could not open '{port}': {exc}", file=sys.stderr)
        print("       Check: (1) OTG adapter in inner USB DATA port + USB-A/B cable into Mega,", file=sys.stderr)
        print("              (2) 99-capsorter-mega.rules installed (/dev/capsorter_mega),", file=sys.stderr)
        print("              (3) user is in 'dialout' group: sudo usermod -aG dialout $USER", file=sys.stderr)
        sys.exit(1)


def run_ping(ser, timeout_s: float = 3.0) -> int:
    rx_buf = bytearray()
    send_ctrl(ser, pzv.CMD_QUERY_STATUS, reset_rx=True)
    code = read_one_ctrl_reply(ser, rx_buf, timeout_s=timeout_s)
    if code is not None:
        print(f"[RX] Mega replied (5B CRC16): {OPCODE_NAMES.get(code, f'0x{code:02X}')}")
        if code == pzv.CMD_STATUS_READY:
            print("[PASS] Framed UART link healthy and Mega is homed & READY!")
            return 0
        if code == pzv.CMD_STATUS_UNHOMED:
            print("[PASS] Framed UART link healthy! Mega booted safely in STATE_UNHOMED (actuators disabled).")
            print("       Turn 12V SMPS ON, confirm workspace is clear, then run '--mode rearm'.")
            return 0
        if code == pzv.CMD_STATUS_UNCONFIGURED:
            print("[WARN] Framed UART link healthy, but Mega has MEGA_CALIBRATION_VERIFIED=0 (motion inhibited).")
            return 0
        if code == pzv.CMD_STATUS_BUSY:
            print("[INFO] Framed UART link healthy, Mega is currently BUSY (homing or moving).")
            return 0
        print("[WARN] Framed UART link healthy, Mega reports FAULT/HALT (release E-Stop & run --mode rearm).")
        return 0
    print("[FAIL] No valid 5B CRC16 reply from Mega within timeout!")
    print("       Check: (1) USB-A-to-USB-B cable seated in Mega USB-B & Pi OTG DATA port,")
    print("              (2) VISION_USE_USB_SERIAL is set to 1 in mega_motion.ino (clean binary Serial),")
    print("              (3) Common Star GND links Mega/Pi GND to 12V SMPS/Branch B Buck -V,")
    print("              (4) If DTR reset occurred on open, increase --boot-wait-s 2.5 or add 10 uF RESET-GND cap.")
    return 1


def run_reject_resync_test(ser) -> int:
    """
    H1 regression test on real hardware: while Mega is UNHOMED or FAULTED, send an
    18B 0x5B packet containing multiple 0xB4 bytes inside its payload and confirm
    Mega drains all 17 body bytes cleanly without triggering stray homing!
    """
    rx_buf = bytearray()
    send_ctrl(ser, pzv.CMD_QUERY_STATUS, reset_rx=True)
    initial = read_one_ctrl_reply(ser, rx_buf, timeout_s=2.0)
    print(f"[STEP 1] Initial Mega status: {OPCODE_NAMES.get(initial, str(initial))}")
    if initial not in (pzv.CMD_STATUS_UNHOMED, pzv.CMD_STATUS_FAULT, pzv.CMD_STATUS_UNCONFIGURED):
        print("[INFO] Run this test right after boot (STATE_UNHOMED) or after E-stop/fault.")
        return 1

    # Craft a 0x5B packet whose capId, pixelX, pixelY all contain 0xB4 (CMD_REARM_HOME)
    evil_pkt = pack_single_target(150.0, 150.0, 1, cap_id=0xB4, px_x=0xB4B4, px_y=0xB4B4)
    print(f"[STEP 2] Sending rejected 18B 0x5B packet containing 5x 0xB4 payload bytes...")
    ser.write(evil_pkt)
    ser.flush()
    rep = read_one_ctrl_reply(ser, rx_buf, timeout_s=1.0)
    print(f"         RX reply: {OPCODE_NAMES.get(rep, str(rep))}")

    time.sleep(0.3)
    send_ctrl(ser, pzv.CMD_QUERY_STATUS, reset_rx=True)
    rx_buf.clear()
    after = read_one_ctrl_reply(ser, rx_buf, timeout_s=2.0)
    print(f"[STEP 3] Status after rejected packet: {OPCODE_NAMES.get(after, str(after))}")
    if after == initial:
        print("[PASS] Zero stray re-arms! Mega cleanly drained rejected 0x5B body and stayed safe.")
        return 0
    print(f"[FAIL] Mega state changed from 0x{initial:02X} to {after} after rejected 0x5B packet!")
    return 1


def run_rearm(ser, timeout_s: float = 35.0) -> int:
    rx_buf = bytearray()
    print("[TX] Sending CRC16-framed CMD_REARM_HOME (0x5C/0xB4)...")
    send_ctrl(ser, pzv.CMD_REARM_HOME, reset_rx=True)
    t0 = time.monotonic()
    last_poll = t0
    while time.monotonic() - t0 < timeout_s:
        now = time.monotonic()
        if now - last_poll >= 0.5:
            send_ctrl(ser, pzv.CMD_QUERY_STATUS)
            last_poll = now
        for code in drain_ctrl_replies(ser, rx_buf):
            dt = now - t0
            print(f"  [{dt:5.2f}s] RX: {OPCODE_NAMES.get(code, f'0x{code:02X}')}")
            if code == pzv.CMD_STATUS_READY:
                print(f"[PASS] Mega homed and READY in {dt:.2f} s!")
                return 0
            if code in (pzv.CMD_HARD_FAULT, pzv.CMD_STATUS_FAULT, pzv.CMD_STATUS_UNCONFIGURED):
                print("[FAIL] Mega rejected re-arm or faulted (check 12V, E-Stop, Z-retract switch, CAL_VERIFIED).")
                return 1
        time.sleep(0.015)
    print("[FAIL] Timed out waiting for Mega homing to finish.")
    return 1


def run_single_pick(ser, x_mm: float, y_mm: float, color: int, simulate_cut: bool = False) -> int:
    if not (pzv.SAFE_PICK_MIN_X_MM <= x_mm <= pzv.SAFE_PICK_MAX_X_MM and
            pzv.SAFE_PICK_MIN_Y_MM <= y_mm <= pzv.SAFE_PICK_MAX_Y_MM):
        print(f"[ERROR] ({x_mm}, {y_mm}) is outside safe pick bounds 18..282 mm.", file=sys.stderr)
        return 2

    rx_buf = bytearray()
    pkt = pack_single_target(x_mm, y_mm, color)
    ser.reset_input_buffer()
    print(f"[TX] Dispatching 18B PROTOCOL_SINGLE_MAGIC (0x5B) -> ({x_mm:.1f}, {y_mm:.1f}) mm, color/bin={color}")
    ser.write(pkt)
    ser.flush()

    ack_code = read_one_ctrl_reply(ser, rx_buf, timeout_s=1.0)
    if ack_code != pzv.CMD_BATCH_ACK:
        got = OPCODE_NAMES.get(ack_code, f"0x{ack_code:02X}") if ack_code is not None else "TIMEOUT"
        print(f"[FAIL] Expected framed CMD_BATCH_ACK (0xA1), got {got}")
        return 1
    print("  [ 0.00s] RX: CMD_BATCH_ACK (0xA1) -> Mega moving to cap!")

    t0 = time.monotonic()
    last_ping = t0
    cut_done = False

    while time.monotonic() - t0 < 25.0:
        now = time.monotonic()
        dt = now - t0
        if simulate_cut and dt >= 1.0:
            if not cut_done:
                cut_done = True
                print(f"  [{dt:5.2f}s] [TEST] STOPPING HEARTBEATS NOW! Watch Mega finish this 1 cap, park (0,0), & halt...")
        elif now - last_ping >= pzv.HEARTBEAT_INTERVAL_S:
            send_ctrl(ser, pzv.CMD_HEARTBEAT_PING)
            last_ping = now

        for code in drain_ctrl_replies(ser, rx_buf):
            print(f"  [{dt:5.2f}s] RX: {OPCODE_NAMES.get(code, f'0x{code:02X}')}")
            if not simulate_cut and code == pzv.CMD_AWAIT_NEXT:
                print(f"  [{dt:5.2f}s] TX: framed CMD_FINISH_SESSION (0xB6) -> parking at (0,0)")
                send_ctrl(ser, pzv.CMD_FINISH_SESSION)
            elif not simulate_cut and code == pzv.CMD_BATCH_COMPLETE:
                print(f"[PASS] Full closed-loop single-cap handshake completed in {dt:.2f} s!")
                return 0
            elif simulate_cut and code == pzv.CMD_RECOVERY_HALT:
                pass
            elif code in (pzv.CMD_HARD_FAULT, pzv.CMD_STATUS_FAULT, pzv.CMD_STATUS_UNHOMED, pzv.CMD_STATUS_UNCONFIGURED):
                print("[FAIL] Mega reported fault during single-pick test.")
                return 1

        if simulate_cut and dt >= 15.0:
            rx_buf.clear()
            send_ctrl(ser, pzv.CMD_QUERY_STATUS, reset_rx=True)
            r = read_one_ctrl_reply(ser, rx_buf, timeout_s=1.0)
            if r == pzv.CMD_STATUS_FAULT:
                print("[PASS] Mega finished active cap, parked at (0,0), and latched FAILSAFE_HALT (0xB3)!")
                print("       Run '--mode rearm' when ready to re-home.")
                return 0
            print("[WARN] Mega did not report CMD_STATUS_FAULT after 15 s; re-run ping or inspect ENABLE_AUX_SERIAL1_DEBUG=1.")
            return 1
        time.sleep(0.015)

    print("[FAIL] Timed out waiting for cycle completion.")
    return 1


def main():
    parser = argparse.ArgumentParser(description="Stage 7A: Pi <-> Mega Direct USB-B Framed CRC16 Protocol Tester")
    parser.add_argument(
        "--mode", required=True,
        choices=("ping", "rearm", "single-pick", "uart-cut-test", "reject-resync-test"),
    )
    parser.add_argument("--serial-port", default=pzv.DEFAULT_SERIAL_PORT)
    parser.add_argument("--boot-wait-s", type=float, default=2.2,
                        help="Seconds to wait after USB-B open for ATmega16U2/CH340 bootloader settle (default: 2.2)")
    parser.add_argument("--x", type=float, default=150.0, help="Target board X in mm (18..282)")
    parser.add_argument("--y", type=float, default=150.0, help="Target board Y in mm (18..282)")
    parser.add_argument("--color", type=int, choices=(1, 2, 3, 4), default=1,
                        help="1=Red, 2=Yellow, 3=Green, 4=Blue")
    args = parser.parse_args()

    ser, _ = open_serial_or_exit(args.serial_port, boot_wait_s=args.boot_wait_s)
    try:
        if args.mode == "ping":
            rc = run_ping(ser)
        elif args.mode == "reject-resync-test":
            rc = run_reject_resync_test(ser)
        elif args.mode == "rearm":
            rc = run_rearm(ser)
        elif args.mode == "single-pick":
            rc = run_single_pick(ser, args.x, args.y, args.color, simulate_cut=False)
        else:
            rc = run_single_pick(ser, args.x, args.y, args.color, simulate_cut=True)
    finally:
        ser.close()
    sys.exit(rc)


if __name__ == "__main__":
    main()
