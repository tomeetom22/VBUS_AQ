# XIAO raw RS485 receive test

Upload `XIAO_RS485_Read_Test.ino` to the XIAO RP2040 using the Arduino-Pico
core. This uses the same pin mapping as the existing XIAO RS485 tests:

- Breakout RX to D5, TX to D4, and direction control to D2.
- Connect the two RS485 interfaces' A, B, and signal ground connections.
- Match `RS485_BAUD` to the WisBlock sketch (default: 9600, 8N1).
- Open the XIAO USB Serial Monitor at 115200 baud.

`initRS485(baud)` configures the port and direction pin. `readRS485()` waits
for a newline or a timeout (750 ms by default) and returns trimmed text,
including partial text on timeout. The loop prints nonempty messages and
uses `writeRS485()` to send an acknowledgement before returning to receive mode.

The WisBlock may use ArduinoRS485; the XIAO uses the Arduino-Pico
PIO-backed SoftwareSerial implementation for the existing D5/D4 wiring.
These pins cannot be used as hardware UART RX/TX on the XIAO RP2040.
The XIAO does not need ArduinoRS485 installed.

Send newline-terminated text from the WisBlock. Binary bytes may appear as
unreadable characters; use `RS485_Receive_Diagnostic` for a hexadecimal
display instead.
