# UART + (72,64) SECDED GUI

PySide6 desktop GUI for the supplied `basys3_top.v` and host protocol.

## Protocol assumed by this GUI

- `M` + 9 bytes: 72-bit error mask, little-endian, no reply.
- `W` + 8 bytes: 64-bit data word, little-endian.
- Reply: `D` + 8 data bytes + 1 flags byte.
- `C`: request counters.
- Reply: `S` + four little-endian 16-bit counters in this order:
  corrected, uncorrectable, resync, overflow.

Baud: 115200, 8-N-1.

## Install on Windows

Open Command Prompt in this folder:

```bash
py -m venv .venv
.venv\Scripts\activate
python -m pip install -r requirements.txt
python main.py
```

Select the Basys 3 USB-UART COM port (check Device Manager), then click **Connect / Probe**.

## Hardware prerequisites

1. Program the Basys 3 with a bitstream built from the matching `basys3_top.v`,
   `uart_secded_system.v`, and correct Basys 3 XDC.
2. Connect the board using its USB cable.
3. Press the centre reset button if needed.
4. Set SW0 UP to enable error injection. With SW0 down, the FPGA forces the
   injected mask to zero.
5. The PC USB-UART port must be available (close other serial-terminal apps).

## GUI features

- Connection probe using test word `0123456789ABCDEF`.
- Manual 64-bit hexadecimal word transmission.
- Select any codeword bit position 0–71 for single-bit injection.
- Clear injection mask.
- Read corrected, uncorrectable, resync and overflow counters.
- Run a hardware campaign: clean words, all 72 single-bit positions,
  random double-bit and triple-bit errors.
- Export campaign outcomes to CSV.

## Important limitations

- The GUI opens the serial port for each operation. It does not keep a permanent
  serial connection open; this avoids leaving the COM port locked while idle.
- The FPGA protocol has no acknowledgement for `M` commands. The GUI can send
  a mask but cannot independently confirm that the FPGA accepted it.
- A campaign tests actual hardware only when the FPGA is programmed and connected.
- Triple-bit behaviour is outside SECDED's guaranteed correction/detection
  capability; interpret those outcomes experimentally.
- This is a control/validation GUI, not a power measurement instrument.
