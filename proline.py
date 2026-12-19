"""Driver for the AutoEnginuity ProLine VCI (USB 1aa0:0008).

The VCI is a USB HID device, not an ELM327 serial adapter, so python-obd
cannot use it. This talks to it directly through /dev/hidrawN using the
packet format in "ProLine Hardware API.pdf" on the AutoEnginuity CD:

    connector ID ($FF) | command | size hi | size lo | data... | checksum

The size counts command + size bytes + data + checksum, but not the $FF
connector ID. The checksum is the sum of those bytes (low 8 bits).

Usage:
    python proline.py            # adapter self-test, then ask the truck for RPM
    python proline.py 22 1445    # send any PWM request to the engine computer
"""
import glob
import os
import select
import sys

CONNECTOR_ID = 0x02  # this unit answers to 02 (its own ID) or FF
REPORT_SIZE = 64

ERRORS = {
    0x01: "invalid checksum", 0x02: "unknown command", 0x03: "invalid connector ID",
    0x14: "PWM lost arbitration", 0x22: "PWM no response (is the key on?)",
    0x32: "invalid PWM checksum", 0x20: "CAN no response", 0x21: "VPW no response",
    0x23: "ISO no response",
}

# J1850 PWM headers for the 2000 Ford: generic OBD-II, and Ford's engine computer.
OBD_HEADER = bytes([0x61, 0x6A, 0xF1])
PCM_HEADER = bytes([0xC4, 0x10, 0xF1])


class ProLineError(Exception):
    pass


def find_device():
    for path in sorted(glob.glob("/sys/class/hidraw/hidraw*")):
        try:
            with open(os.path.join(path, "device", "uevent")) as f:
                if "HID_ID=0003:00001AA0:" in f.read().upper():
                    return "/dev/" + os.path.basename(path)
        except OSError:
            pass
    return None


class ProLine:
    def __init__(self, path=None):
        self.path = path or find_device()
        if not self.path:
            raise ProLineError("ProLine VCI not found. Is it plugged in?")
        try:
            self.fd = os.open(self.path, os.O_RDWR)
        except PermissionError:
            raise ProLineError(
                f"No permission to open {self.path}. Install the udev rule "
                "(see 99-proline.rules) and replug the adapter.")
        self.drain()

    def close(self):
        os.close(self.fd)

    def drain(self):
        while select.select([self.fd], [], [], 0)[0]:
            os.read(self.fd, REPORT_SIZE)

    def command(self, cmd, data=b"", timeout=0.5):
        size = 4 + len(data)
        body = bytes([cmd, size >> 8, size & 0xFF]) + bytes(data)
        body += bytes([sum(body) & 0xFF])
        packet = bytes([CONNECTOR_ID]) + body
        # Linux hidraw: first byte is the report ID (0 = none), then 64 bytes.
        os.write(self.fd, b"\x00" + packet.ljust(REPORT_SIZE, b"\x00"))
        return self.read(timeout)

    def read(self, timeout=0.5):
        if not select.select([self.fd], [], [], timeout)[0]:
            raise ProLineError("adapter did not answer")
        raw = os.read(self.fd, REPORT_SIZE)
        # Some firmware echoes the connector ID first; skip it if present.
        if raw and raw[0] == CONNECTOR_ID:
            raw = raw[1:]
        more = bool(raw[1] & 0x80)
        size = ((raw[1] & 0x7F) << 8) | raw[2]
        packet = raw[:size]
        if len(packet) < 4:
            raise ProLineError(f"bad reply: {raw[:16].hex(' ')}")
        # Firmware 36 leaves a wrong checksum on short replies (it echoes the
        # request's checksum), so a mismatch is not treated as an error.
        if packet[0] == 0xB0:
            code = packet[3]
            raise ProLineError(ERRORS.get(code, f"adapter error ${code:02X}"))
        return packet[0], packet[3:-1], more

    # ---- adapter info ----
    def connector_id(self):
        return self.command(0x01)[1].hex()

    def firmware(self):
        return self.command(0x02)[1][0]

    def interfaces(self):
        mask = self.command(0x04)[1][0]
        names = ["VPW", "PWM", "CAN 11-bit", "ISO9141-2", "KWP2000", "Chrysler SCI", "CAN 29-bit"]
        return [n for i, n in enumerate(names) if mask >> i & 1]

    def voltage(self):
        d = self.command(0x0A)[1]
        return ((d[0] << 8) | d[1]) * 0.007326

    # ---- J1850 PWM ----
    def pwm(self, message, header=OBD_HEADER, timeout=0.5):
        """Send one PWM message, return the data bytes of every reply."""
        _, data, more = self.command(0x21, header + bytes(message), timeout)
        replies = [data]
        index = 0
        while more:
            _, data, more = self.command(0x0B, bytes([index]))
            replies.append(data)
            index += 1
        return replies


def self_test():
    vci = ProLine()
    print(f"Adapter: {vci.path}")
    print(f"  connector ID: {vci.connector_id()}")
    print(f"  firmware:     {vci.firmware()}")
    print(f"  interfaces:   {', '.join(vci.interfaces())}")
    try:
        print(f"  pin 16 volts: {vci.voltage():.1f} V")
    except ProLineError as e:
        print(f"  pin 16 volts: not available ({e})")
    print("Asking the truck for RPM (mode 01 PID 0C) over J1850 PWM...")
    try:
        for r in vci.pwm([0x01, 0x0C]):
            print(f"  reply: {r.hex(' ')}")
            if len(r) >= 6 and r[3] == 0x41 and r[4] == 0x0C:
                print(f"  RPM = {((r[5] << 8) | r[6]) / 4:.0f}")
    except ProLineError as e:
        print(f"  {e}")
    vci.close()


if __name__ == "__main__":
    try:
        if len(sys.argv) > 1:
            vci = ProLine()
            msg = bytes.fromhex("".join(sys.argv[1:]))
            for r in vci.pwm(msg, header=PCM_HEADER):
                print(r.hex(" "))
        else:
            self_test()
    except ProLineError as e:
        sys.exit(f"Error: {e}")
