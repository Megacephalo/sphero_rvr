## ADDED Requirements

### Requirement: Packet framing
The protocol library SHALL frame every outgoing packet as `SOP (0x8D)`, the escaped packet
body, then `EOP (0xD8)`. The unescaped packet body SHALL be laid out as: `flags`, optional
`target` (when flag `has_target` 0x10 is set), optional `source` (when flag `has_source` 0x20
is set), `did`, `cid`, `seq`, optional `error_code` (responses only), payload bytes, checksum.

#### Scenario: Command with target and no payload
- **WHEN** a command with flags `requests_response | is_activity | has_target` (0x1A), target 0x01, DID 0x13, CID 0x0D, sequence 0x05 and an empty payload is encoded
- **THEN** the output is `8D 1A 01 13 0D 05 BF D8`, where `BF` = `~(0x1A+0x01+0x13+0x0D+0x05) & 0xFF`

#### Scenario: Golden vectors match captured robot traffic
- **WHEN** each frame in the golden-vector fixtures (captured from the real robot by the characterisation tool) is decoded and re-encoded from its decoded fields
- **THEN** decoding succeeds with a valid checksum and the re-encoded bytes are identical to the captured bytes

### Requirement: Checksum
The checksum byte SHALL be the bitwise complement of the low 8 bits of the sum of all
unescaped body bytes preceding it (`~sum & 0xFF`). A received packet SHALL be accepted only if
the low 8 bits of the sum of all its unescaped body bytes, including the checksum, equal 0xFF.

#### Scenario: Valid checksum accepted
- **WHEN** a frame whose body bytes plus checksum sum to 0xFF (mod 256) is decoded
- **THEN** decoding succeeds and yields the packet

#### Scenario: Corrupted byte rejected
- **WHEN** any single body byte of a valid frame is altered before decoding
- **THEN** decoding reports a checksum error and yields no packet

### Requirement: Byte escaping
When encoding, every body byte equal to 0x8D, 0xD8 or 0xAB SHALL be replaced by the escape
byte 0xAB followed by 0x05, 0x50 or 0x23 respectively. When decoding, the inverse mapping
SHALL be applied; an escape byte followed by any other value SHALL be a framing error.

#### Scenario: Reserved bytes in payload are escaped
- **WHEN** a payload containing 0x8D, 0xD8 and 0xAB is encoded
- **THEN** none of those values appear between SOP and EOP except as the escape sequences `AB 05`, `AB 50`, `AB 23`

#### Scenario: Escape round trip
- **WHEN** an arbitrary payload of 0–255 bytes covering every byte value is encoded and then decoded
- **THEN** the decoded payload equals the original

#### Scenario: Invalid escape sequence
- **WHEN** a frame containing `AB 7F` is decoded
- **THEN** decoding reports a framing error

### Requirement: Streaming decoder with resynchronisation
The decoder SHALL accept bytes incrementally in arbitrary chunk sizes and emit each complete
packet exactly once. Bytes before an SOP SHALL be discarded. After a framing or checksum error
the decoder SHALL resume at the next SOP without losing subsequent valid packets.

#### Scenario: Packet split across reads
- **WHEN** one valid frame is fed to the decoder one byte at a time
- **THEN** exactly one packet is emitted, after the EOP byte is fed

#### Scenario: Several packets in one read
- **WHEN** three valid frames are fed in a single buffer
- **THEN** three packets are emitted in order

#### Scenario: Garbage between packets
- **WHEN** random non-SOP bytes, then a frame with a bad checksum, then a valid frame are fed
- **THEN** exactly one packet (the valid frame) is emitted and one checksum error is counted

#### Scenario: Oversized frame
- **WHEN** more than the maximum frame length (configurable, default 512 bytes) is received after an SOP without an EOP
- **THEN** the partial frame is discarded, a framing error is counted, and decoding resumes at the next SOP

### Requirement: Header flags and fields
The library SHALL expose typed accessors for every header flag (is_response 0x01,
requests_response 0x02, requests_response_if_error 0x04, is_activity 0x08, has_target 0x10,
has_source 0x20, has_more_flags 0x80) and SHALL reject decoding of packets with
`has_more_flags` set, as the reference SDK does not define extended flags.

#### Scenario: Response carries error code
- **WHEN** a frame with the `is_response` flag and an error-code byte of 0x07 is decoded
- **THEN** the packet reports `is_response == true` and error code `bad_data_value`

#### Scenario: Extended flags rejected
- **WHEN** a frame with flag 0x80 set is decoded
- **THEN** decoding reports an unsupported-header error

### Requirement: Payload serialisation
Multi-byte payload values SHALL be serialised big-endian. The library SHALL provide
symmetric pack/unpack helpers for `uint8/16/32`, `int8/16/32` and IEEE-754 `float32`.

#### Scenario: Float round trip
- **WHEN** the float `-0.25` is packed
- **THEN** the bytes are `BE 80 00 00` and unpacking them yields `-0.25`

#### Scenario: Short payload
- **WHEN** a uint32 is unpacked from a payload with only 3 remaining bytes
- **THEN** the helper reports an out-of-range error instead of reading past the buffer

### Requirement: Error codes
The library SHALL map response error codes 0x00–0x0A to named values (`success`, `bad_did`,
`bad_cid`, `not_yet_implemented`, `restricted`, `bad_data_length`, `failed`,
`bad_data_value`, `busy`, `bad_tid`, `target_unavailable`) and SHALL represent any other value
as `unknown` while preserving the raw byte.

#### Scenario: Unknown error code preserved
- **WHEN** a response with error byte 0x42 is decoded
- **THEN** the error is reported as `unknown` with raw value 0x42
