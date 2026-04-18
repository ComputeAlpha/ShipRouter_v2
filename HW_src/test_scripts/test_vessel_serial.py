#!/usr/bin/env python3
"""
ShipRouter v2 — Pi Serial Test Script
======================================

Simulates the Raspberry Pi's role in the vessel system:
  1. Reads upstream GPS+fuel JSON from Arduino at 5Hz
  2. Sends downstream LoRa TX commands on-demand

Usage:
  python3 test_vessel_serial.py /dev/ttyACM0          # Linux / Pi
  python3 test_vessel_serial.py /dev/cu.usbmodemXXXX  # macOS
  python3 test_vessel_serial.py COM3                   # Windows

Controls (press key + Enter):
  t  — Send a test LoRa TX command with mock payload
  f  — Send a TX command with fuel=0 (low fuel alert)
  b  — Send a TX with oversized payload (tests error handling)
  s  — Print stats (packets received, TX sent)
  q  — Quit

Requirements:
  pip install pyserial
"""

import sys
import json
import time
import threading
import serial

# =============================================================================
# Configuration
# =============================================================================
BAUD_RATE = 115200
MOCK_PAYLOAD_OK   = '{"s":"v01","f":1,"la":11.002,"lo":76.909,"q":0}'
MOCK_PAYLOAD_LOW  = '{"s":"v01","f":0,"la":11.002,"lo":76.909,"q":0}'
MOCK_PAYLOAD_BIG  = '{"s":"v01","f":1,"la":11.002056789,"lo":76.909056789,"extra":"this_is_way_too_long_for_lora"}'

# =============================================================================
# Stats
# =============================================================================
stats = {
    "rx_total": 0,
    "rx_json": 0,
    "rx_comment": 0,
    "rx_ack": 0,
    "tx_sent": 0,
    "last_fuel": None,
    "last_nmea": None,
    "start_time": time.time(),
}

# =============================================================================
# Serial Reader Thread
# =============================================================================
def reader_thread(ser):
    """Continuously read lines from Arduino and display them."""
    while True:
        try:
            raw = ser.readline()
            if not raw:
                continue

            line = raw.decode("utf-8", errors="replace").strip()
            if not line:
                continue

            stats["rx_total"] += 1

            # Comment lines (startup banner)
            if line.startswith("#"):
                stats["rx_comment"] += 1
                print(f"  \033[90m{line}\033[0m")  # dim grey
                continue

            # Try to parse as JSON
            try:
                data = json.loads(line)
            except json.JSONDecodeError:
                print(f"  \033[33m[RAW] {line}\033[0m")  # yellow
                continue

            # ACK from Arduino (response to our TX command)
            if "ack" in data:
                stats["rx_ack"] += 1
                if "err" in data:
                    print(f"  \033[91m[ACK] ERROR: {data['err']}"
                          f" (len={data.get('len','?')})\033[0m")
                else:
                    print(f"  \033[96m[ACK] TX OK — {data['len']}B payload, "
                          f"seq #{data.get('seq','?')}\033[0m")
                continue

            # GPS + Fuel JSON (upstream data)
            if "fuel" in data and "nmea" in data:
                stats["rx_json"] += 1
                stats["last_fuel"] = data["fuel"]

                nmea = data["nmea"]
                stats["last_nmea"] = nmea

                # Color-code fuel status
                fuel_str = ("\033[92mOK\033[0m" if data["fuel"] == 1
                            else "\033[91mLOW\033[0m")

                # Shorten NMEA for display (show type + first few fields)
                nmea_short = nmea[:50] + "..." if len(nmea) > 50 else nmea

                # Only print every 5th packet to avoid flooding terminal
                if stats["rx_json"] % 5 == 1:
                    print(f"  [GPS] fuel={fuel_str}  {nmea_short}")
                continue

            # Unknown JSON
            print(f"  \033[33m[JSON] {line}\033[0m")

        except serial.SerialException:
            print("\n\033[91mSerial disconnected.\033[0m")
            break
        except Exception as e:
            print(f"\n\033[91mReader error: {e}\033[0m")
            break


# =============================================================================
# Send LoRa TX Command
# =============================================================================
def send_tx(ser, payload_json: str, label: str = ""):
    """Send a LoRa TX command to Arduino."""
    cmd = json.dumps(
        {"cmd": "tx", "payload": json.loads(payload_json)},
        separators=(",", ":"),
    )
    ser.write((cmd + "\n").encode("utf-8"))
    stats["tx_sent"] += 1
    tag = f" ({label})" if label else ""
    print(f"\n\033[94m[TX CMD]{tag} → {cmd}\033[0m")
    print(f"  Waiting for ACK...")


# =============================================================================
# Print Stats
# =============================================================================
def print_stats():
    elapsed = time.time() - stats["start_time"]
    rate = stats["rx_json"] / elapsed if elapsed > 0 else 0
    print(f"\n{'='*50}")
    print(f"  Runtime     : {elapsed:.0f}s")
    print(f"  RX total    : {stats['rx_total']} lines")
    print(f"  RX GPS/fuel : {stats['rx_json']} packets ({rate:.1f} Hz)")
    print(f"  RX comments : {stats['rx_comment']}")
    print(f"  RX ACKs     : {stats['rx_ack']}")
    print(f"  TX commands  : {stats['tx_sent']}")
    print(f"  Last fuel   : {stats['last_fuel']}")
    nmea = stats['last_nmea']
    if nmea:
        print(f"  Last NMEA   : {nmea[:60]}...")
    print(f"{'='*50}\n")


# =============================================================================
# Main
# =============================================================================
def main():
    if len(sys.argv) < 2:
        print(f"Usage: {sys.argv[0]} <serial_port>")
        print(f"  e.g.: {sys.argv[0]} /dev/ttyACM0")
        sys.exit(1)

    port = sys.argv[1]
    print(f"\n\033[1mShipRouter v2 — Pi Serial Test\033[0m")
    print(f"Port: {port} @ {BAUD_RATE} baud")
    print(f"Commands: t=test TX, f=low fuel TX, b=big payload, s=stats, q=quit\n")

    try:
        ser = serial.Serial(port, BAUD_RATE, timeout=1)
    except serial.SerialException as e:
        print(f"\033[91mCannot open {port}: {e}\033[0m")
        sys.exit(1)

    time.sleep(2)  # Wait for Arduino reset after serial open

    # Start reader thread
    reader = threading.Thread(target=reader_thread, args=(ser,), daemon=True)
    reader.start()

    # Command loop
    try:
        while True:
            cmd = input().strip().lower()

            if cmd == "t":
                send_tx(ser, MOCK_PAYLOAD_OK, "test OK payload")

            elif cmd == "f":
                send_tx(ser, MOCK_PAYLOAD_LOW, "fuel LOW alert")

            elif cmd == "b":
                send_tx(ser, MOCK_PAYLOAD_BIG, "oversized — expect error")

            elif cmd == "s":
                print_stats()

            elif cmd == "q":
                print("\nExiting...")
                break

            elif cmd:
                print(f"  Unknown command: '{cmd}' (use t/f/b/s/q)")

    except (KeyboardInterrupt, EOFError):
        print("\n\nInterrupted.")

    finally:
        ser.close()
        print_stats()
        print("Serial closed. Bye.")


if __name__ == "__main__":
    main()
