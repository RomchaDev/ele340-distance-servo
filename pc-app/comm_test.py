"""PC-link test with the control node's COMM_TEST firmware (Modbus RTU, slave 1).

Type k + Enter to toggle the PC test LED (LD5). When the control node's USER button is released,
prints how long it was pressed and clears the value.

Usage: set PORT below, then run python comm_test.py
"""

import queue
import threading
import time

import minimalmodbus

PORT = "COM5"               # FT232R's virtual COM port (Windows Device Manager, "Ports (COM & LPT)")
BAUD = 115200
SLAVE_ADDRESS = 1
TIMEOUT_S = 0.2

REG_TEST_COMMAND = 17
REG_TEST_VALUE = 18         # press duration [ms], 0 = no new press
FC_WRITE_ONE = 6            # the firmware supports 03 and 06 only; minimalmodbus defaults to 16


def read_lines(lines):
    """Reads lines from stdin forever and queues them stripped and lower-case."""
    while True:
        lines.put(input().strip().lower())


def send(slave, letter):     # test command to the control node (function 06)
    slave.write_register(REG_TEST_COMMAND, ord(letter), functioncode=FC_WRITE_ONE)


def main():
    """Opens the port, then every 100 ms sends k when typed and prints and clears each USER button press."""
    slave = minimalmodbus.Instrument(PORT, SLAVE_ADDRESS)
    slave.serial.baudrate = BAUD
    slave.serial.timeout = TIMEOUT_S

    lines = queue.Queue()
    threading.Thread(target=read_lines, args=(lines,), daemon=True).start()
    print("Type k + Enter to toggle LD5. Press and release the control node's USER button.")

    while True:
        try:
            while not lines.empty():
                if lines.get() == "k":
                    send(slave, "k")
            pressed_ms = slave.read_register(REG_TEST_VALUE)
            if pressed_ms != 0:
                print(f"USER button pressed for {pressed_ms / 1000:.2f} s")
                send(slave, "r")
        except (minimalmodbus.ModbusException, OSError) as error:
            print(f"no valid reply: {error}")
        time.sleep(0.1)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
