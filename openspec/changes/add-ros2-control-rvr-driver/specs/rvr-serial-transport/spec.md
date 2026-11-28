## ADDED Requirements

### Requirement: Transport abstraction
`sphero_rvr_core` SHALL define an abstract byte-transport interface (open, close, write,
read-with-timeout, is_open) that the client depends on, so that unit tests can substitute an
in-memory fake and production code can use a POSIX serial port.

#### Scenario: Client runs against a fake transport
- **WHEN** the client is constructed with an in-memory fake transport
- **THEN** all client unit tests run without any serial device present

### Requirement: Serial port configuration
The POSIX serial transport SHALL open the configured device path (default `/dev/ttyTHS1`) in
raw mode at the configured baud rate (default 115200), 8 data bits, no parity, 1 stop bit, no
hardware or software flow control.

#### Scenario: Port opened in raw 8N1 mode
- **WHEN** the transport opens a pseudo-terminal created by the test
- **THEN** the termios settings read back from the device show raw mode, 115200 baud, CS8, no PARENB, no CSTOPB, no CRTSCTS, no IXON/IXOFF

#### Scenario: Missing device
- **WHEN** the transport opens a path that does not exist
- **THEN** `open` fails with an error that names the path and the OS error, and `is_open` is false

#### Scenario: Permission denied
- **WHEN** the transport opens a device the process cannot read and write
- **THEN** `open` fails with a permission error whose message mentions the `dialout` group

### Requirement: Bounded-time I/O
Reads SHALL return within the requested timeout with zero or more bytes, never blocking
indefinitely. Writes SHALL either write all bytes or report failure.

#### Scenario: Read timeout with no data
- **WHEN** `read` is called with a 20 ms timeout and the peer sends nothing
- **THEN** it returns zero bytes in no less than 20 ms and no more than 40 ms

#### Scenario: Read returns available bytes
- **WHEN** the peer writes 10 bytes and `read` is called with a 100 ms timeout
- **THEN** `read` returns those 10 bytes before the timeout expires

### Requirement: Disconnection reporting
The transport SHALL report an I/O error (distinct from a timeout) when the underlying device
is closed or removed, and SHALL transition to not-open.

#### Scenario: Peer closes the pseudo-terminal
- **WHEN** the test closes the master side of the pseudo-terminal while the transport is reading
- **THEN** the read reports an I/O error and `is_open` becomes false
