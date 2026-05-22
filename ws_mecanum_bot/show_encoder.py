#!/usr/bin/env python3
import argparse
import math
import time
import serial


def sign_text(value):
    if value > 0:
        return "+"
    if value < 0:
        return "-"
    return "0"


def main():
    parser = argparse.ArgumentParser(description="Show raw encoder counts continuously")
    parser.add_argument("--port", default="/dev/ttyACM0", help="Serial port, default /dev/ttyACM0")
    parser.add_argument("--baud", type=int, default=115200, help="Baudrate, default 115200")
    parser.add_argument("--cpr", type=float, default=985.5, help="Encoder counts per revolution")
    parser.add_argument("--sign-fl", type=int, default=1, choices=[-1, 1])
    parser.add_argument("--sign-fr", type=int, default=1, choices=[-1, 1])
    parser.add_argument("--sign-rl", type=int, default=1, choices=[-1, 1])
    parser.add_argument("--sign-rr", type=int, default=1, choices=[-1, 1])
    args = parser.parse_args()

    signs = [args.sign_fl, args.sign_fr, args.sign_rl, args.sign_rr]
    names = ["FL", "FR", "RL", "RR"]

    print("Opening serial...")
    print(f"PORT={args.port}, BAUD={args.baud}, CPR={args.cpr}")
    print("Expected packet: ENC,count_fl,count_fr,count_rl,count_rr,dt_ms")
    print("Press Ctrl+C to stop")
    print()

    ser = serial.Serial(args.port, args.baud, timeout=1)
    time.sleep(2.0)
    ser.reset_input_buffer()

    last_counts = None
    packet_count = 0
    last_print_time = time.time()

    try:
        while True:
            line = ser.readline().decode("utf-8", errors="ignore").strip()

            if not line:
                continue

            if not line.startswith("ENC,"):
                # In case Arduino prints debug messages
                print(f"OTHER: {line}")
                continue

            parts = line.split(",")

            if len(parts) != 6:
                print(f"BAD PACKET: {line}")
                continue

            try:
                raw_counts = [
                    int(parts[1]),
                    int(parts[2]),
                    int(parts[3]),
                    int(parts[4]),
                ]
                dt_ms = float(parts[5])
            except ValueError:
                print(f"PARSE ERROR: {line}")
                continue

            if dt_ms <= 0:
                print(f"BAD dt_ms: {line}")
                continue

            signed_counts = [raw_counts[i] * signs[i] for i in range(4)]

            if last_counts is None:
                last_counts = signed_counts[:]
                print("First packet received:")
                print(f"RAW    FL={raw_counts[0]:>10} FR={raw_counts[1]:>10} RL={raw_counts[2]:>10} RR={raw_counts[3]:>10}")
                print(f"SIGNED FL={signed_counts[0]:>10} FR={signed_counts[1]:>10} RL={signed_counts[2]:>10} RR={signed_counts[3]:>10}")
                print()
                continue

            dt_sec = dt_ms / 1000.0
            delta = [signed_counts[i] - last_counts[i] for i in range(4)]
            last_counts = signed_counts[:]

            rev_s = [delta[i] / args.cpr / dt_sec for i in range(4)]
            rpm = [rev_s[i] * 60.0 for i in range(4)]

            packet_count += 1
            now = time.time()

            print("=" * 90)
            print(f"RAW LINE: {line}")
            print(f"dt_ms={dt_ms:.2f}")

            print(
                "RAW    "
                f"FL={raw_counts[0]:>10}  "
                f"FR={raw_counts[1]:>10}  "
                f"RL={raw_counts[2]:>10}  "
                f"RR={raw_counts[3]:>10}"
            )

            print(
                "SIGNED "
                f"FL={signed_counts[0]:>10}  "
                f"FR={signed_counts[1]:>10}  "
                f"RL={signed_counts[2]:>10}  "
                f"RR={signed_counts[3]:>10}"
            )

            print(
                "DELTA  "
                f"FL={delta[0]:>+10}  "
                f"FR={delta[1]:>+10}  "
                f"RL={delta[2]:>+10}  "
                f"RR={delta[3]:>+10}"
            )

            print(
                "DIR    "
                f"FL={sign_text(delta[0]):>10}  "
                f"FR={sign_text(delta[1]):>10}  "
                f"RL={sign_text(delta[2]):>10}  "
                f"RR={sign_text(delta[3]):>10}"
            )

            print(
                "RPM    "
                f"FL={rpm[0]:>+10.2f}  "
                f"FR={rpm[1]:>+10.2f}  "
                f"RL={rpm[2]:>+10.2f}  "
                f"RR={rpm[3]:>+10.2f}"
            )

            if now - last_print_time >= 5.0:
                rate = packet_count / (now - last_print_time)
                print(f"Packet rate approx: {rate:.2f} Hz")
                packet_count = 0
                last_print_time = now

    except KeyboardInterrupt:
        print()
        print("Stopped by user.")

    finally:
        try:
            ser.close()
        except Exception:
            pass


if __name__ == "__main__":
    main()
