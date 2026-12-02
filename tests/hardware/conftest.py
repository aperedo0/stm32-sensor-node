import glob
import os
import time

import pytest
import serial

BAUD_RATE = 115200
PROMPT = b"> "
RESPONSE_TIMEOUT_SECONDS = 2.0

def find_board_port():
    port_from_environment = os.environ.get("BOARD_PORT")

    if(port_from_environment):
        return port_from_environment

    candidate_ports = glob.glob("/dev/cu.usbmodem*")

    if not candidate_ports:
        pytest.exit("No board found")

    return candidate_ports[0]

class BoardShell:
    def __init__(self, serial_port):
        self.serial_port = serial_port
        
    def read_until_prompt(self):
        received_bytes = b""
        deadline = time.monotonic() + RESPONSE_TIMEOUT_SECONDS
        while time.monotonic() < deadline:
            received_bytes += self.serial_port.read(self.serial_port.in_waiting or 1)
            if received_bytes.endswith(PROMPT):
                return received_bytes.decode("ascii", errors="replace")

        raise TimeoutError("No prompt from board")

    def send_command(self, command):
        command_bytes = command.encode("ascii")
        command_bytes += b"\r"
        self.serial_port.write(command_bytes)
        raw_response = self.read_until_prompt()
        lines = raw_response.split("\r\n")

        return lines[1:-1]

@pytest.fixture(scope="session")
def board():
    with serial.Serial(find_board_port(), BAUD_RATE, timeout=0.1) as serial_port:
        time.sleep(0.2)

        serial_port.reset_input_buffer()

        shell = BoardShell(serial_port)

        serial_port.write(b"\r")

        shell.read_until_prompt()

        shell.send_command("auto_off")

        yield shell
