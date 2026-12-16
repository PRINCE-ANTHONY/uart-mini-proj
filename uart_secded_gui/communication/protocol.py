"""Protocol implemented by basys3_top.v.

Host -> FPGA:
  b'M' + 9 little-endian bytes: 72-bit fault mask (no acknowledgement)
  b'W' + 8 little-endian bytes: 64-bit payload
  b'C': request counters

FPGA -> Host:
  b'D' + 8 little-endian data bytes + flags byte
  b'S' + four little-endian uint16 counters:
       corrected, uncorrectable, resync, overflow
"""
from dataclasses import dataclass

BAUD = 115200
FLAG_CORRECTED = 0x1
FLAG_UNCORRECTABLE = 0x2
FLAG_FRAMING = 0x4

@dataclass
class WordReply:
    data: int
    flags: int

@dataclass
class Counters:
    corrected: int
    uncorrectable: int
    resync: int
    overflow: int

class BoardProtocol:
    def __init__(self, serial_port):
        self.ser = serial_port

    def set_mask(self, mask: int):
        if not 0 <= mask < (1 << 72):
            raise ValueError("Fault mask must be a 72-bit unsigned value.")
        self.ser.write(b"M" + mask.to_bytes(9, "little"))
        self.ser.flush()

    def send_word(self, word: int) -> WordReply:
        if not 0 <= word < (1 << 64):
            raise ValueError("Data word must be a 64-bit unsigned value.")
        self.ser.write(b"W" + word.to_bytes(8, "little"))
        self.ser.flush()
        header = self._read_exact(1)
        if header != b"D":
            raise TimeoutError(f"Expected reply header 'D', received {header!r}")
        body = self._read_exact(9)
        return WordReply(int.from_bytes(body[:8], "little"), body[8] & 0x07)

    def read_counters(self) -> Counters:
        self.ser.write(b"C")
        self.ser.flush()
        header = self._read_exact(1)
        if header != b"S":
            raise TimeoutError(f"Expected counter header 'S', received {header!r}")
        raw = self._read_exact(8)
        vals = [int.from_bytes(raw[i:i+2], "little") for i in range(0, 8, 2)]
        return Counters(*vals)

    def _read_exact(self, count: int) -> bytes:
        data = self.ser.read(count)
        if len(data) != count:
            raise TimeoutError(f"Serial timeout: expected {count} bytes, received {len(data)}")
        return data
