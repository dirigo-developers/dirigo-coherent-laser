from serial import Serial

with Serial("COM9", baudrate=19200, timeout=2, write_timeout=2) as port:
    for request in (b"?S\r\n", b"?S\r\n", b"?VW\r\n"):
        port.write(request)
        print(repr(request), "->", repr(port.read(128)))
