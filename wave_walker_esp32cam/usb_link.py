"""Send motor commands to the Pico or Uno over USB."""

from secrets import randbelow
from time import monotonic, sleep

PICO_MAX_PWM = 255
CONTROLLERS = {
    "PICO": ("Raspberry Pi Pico", "GP8", PICO_MAX_PWM),
    "UNO": ("Arduino Uno", "D2", 120),
    "": ("Walker controller", "Motor", 120),  # Older firmware.
}


class USBLink:
    def __init__(self, port, max_pwm=PICO_MAX_PWM):
        import serial

        self.serial = serial.Serial(port, 115200, timeout=0.02, write_timeout=0.1)
        self.session = None
        self.sequence = 0
        self.max_pwm = max_pwm

        try:
            sleep(2.0)  # Wait for a USB reset.
            self.serial.reset_input_buffer()
            self.serial.write(b"HALT\nHELLO\n")
            deadline = monotonic() + 1.0

            while monotonic() < deadline:
                line = self.read_reply()
                fields = line.split()
                if fields[:3] != ["READY", "WALKER", "1"]:
                    continue
                if len(fields) not in (5, 6) or fields[3] not in ("0", "1"):
                    raise RuntimeError(f"Invalid WALKER 1 reply: {line}")
                board = fields[5] if len(fields) == 6 else ""
                if board not in CONTROLLERS:
                    raise RuntimeError(f"Unsupported walker board: {board}")
                self.board_name, self.enable_pin, board_limit = CONTROLLERS[board]
                if not fields[4].isdecimal() or not 1 <= int(fields[4]) <= board_limit:
                    raise RuntimeError(f"Invalid PWM limit in WALKER 1 reply: {line}")
                self.enabled = fields[3] == "1"
                self.max_pwm = min(max_pwm, int(fields[4]))
                return

            raise RuntimeError(
                "No reply from walker_usb.ino. Check the USB port and close Serial Monitor. "
                "If the motor test is still loaded, upload walker_usb.ino."
            )
        except BaseException:
            self.serial.close()
            raise

    def read_reply(self):
        line = self.serial.readline().decode("ascii", "replace").strip()
        if line:
            print(f"USB RX: {line}", flush=True)
        return line

    def send_command(self, command, expected):
        try:
            self.serial.write((command + "\n").encode("ascii"))
            deadline = monotonic() + 0.12

            while monotonic() < deadline:
                line = self.read_reply()
                if line == expected:
                    return
                if line.startswith("ERR "):
                    raise RuntimeError(f"{self.board_name}: {line}")

            raise RuntimeError(f"No command acknowledgement from {self.board_name}. Stopping.")
        except BaseException:
            self.halt()
            raise

    def arm(self):
        session = randbelow(2**31 - 1) + 1
        self.send_command(f"ARM {session}", f"ACK ARM {session}")
        self.session, self.sequence = session, 0

    def drive(self, left, right):
        if self.session is None:
            raise RuntimeError("Motor link is not armed")
        if any(type(v) is not int or abs(v) > self.max_pwm for v in (left, right)):
            self.halt()
            raise ValueError("Invalid motor command")

        self.sequence += 1
        self.send_command(
            f"DRIVE {self.session} {self.sequence} {left} {right}",
            f"ACK DRIVE {self.session} {self.sequence}",
        )

    def halt(self):
        self.session = None
        try:
            self.serial.write(b"HALT\n")
        except Exception:
            pass

    def close(self):
        self.halt()
        self.serial.close()
