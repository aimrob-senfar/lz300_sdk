# Common SDK code

`ISerialTransport` defines the serial interface used by the chassis API.
`PosixSerialTransport` configures raw 8N1, opens the device exclusively, and
reports read timeouts separately from I/O errors.
