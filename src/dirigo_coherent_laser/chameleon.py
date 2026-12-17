import re
from math import isfinite
from threading import Lock

from dirigo import units
from dirigo.hw_interfaces.laser import Laser
from dirigo.hw_interfaces.shutter import Shutter
from serial import Serial

_LINE_END = b"\r\n"
_MAX_REPLY_BYTES = 256
_PROMPT = re.compile(r"\A(?:CHAMELEON|VERDI)>\s*", re.IGNORECASE)
_DEVICE_ERRORS = ("RANGE ERROR:", "COMMAND ERROR:", "QUERY ERROR:")


class ChameleonProtocolError(RuntimeError):
    """The controller rejected an instruction or returned an invalid reply."""


class _Controller:
    def __init__(self, port: str, baudrate: int, timeout: float) -> None:
        if not isfinite(timeout) or timeout <= 0:
            raise ValueError("timeout must be a finite, positive number of seconds.")

        self._lock = Lock()
        self._serial = Serial(
            port=port,
            baudrate=baudrate,
            timeout=timeout,
            write_timeout=timeout,
        )

    def disconnect(self) -> None:
        with self._lock:
            self._serial.close()

    def command(self, instruction: str) -> None:
        reply = self._exchange(instruction)
        if reply:
            raise ChameleonProtocolError(
                f"Expected an empty acknowledgment for {instruction!r}, got {reply!r}."
            )

    def query(self, instruction: str) -> str:
        reply = self._exchange(instruction)
        if not reply:
            raise ChameleonProtocolError(f"Missing data in reply to {instruction!r}.")
        return reply

    def _exchange(self, instruction: str) -> str:
        request = instruction.encode("ascii") + _LINE_END
        with self._lock:
            serial_port = self._serial
            if not serial_port.is_open:
                raise ConnectionError(
                    f"Chameleon serial port {serial_port.port!r} is closed. "
                    "Create a new laser driver instance to reconnect."
                )

            try:
                if serial_port.write(request) != len(request):
                    raise TimeoutError(f"Incomplete write for {instruction!r}.")
                raw = serial_port.read_until(_LINE_END, size=_MAX_REPLY_BYTES)
                if not raw.endswith(_LINE_END):
                    if len(raw) == _MAX_REPLY_BYTES:
                        raise ChameleonProtocolError(
                            f"Reply to {instruction!r} exceeded the framing limit."
                        )
                    raise TimeoutError(
                        f"No complete reply to {request!r} on {serial_port.port!r} "
                        f"at {serial_port.baudrate} baud. Received {raw!r}."
                    )
            except (OSError, ChameleonProtocolError):
                # A late reply could otherwise be mistaken for the next reply.
                serial_port.close()
                raise

        try:
            reply = raw.decode("ascii").strip()
        except UnicodeDecodeError as exc:
            raise ChameleonProtocolError(
                f"Non-ASCII reply to {instruction!r}."
            ) from exc

        # A prompt printed after the previous CRLF can prefix the next reply.
        reply = _PROMPT.sub("", reply, count=1).removeprefix(instruction).lstrip()
        if reply.upper().startswith(_DEVICE_ERRORS):
            raise ChameleonProtocolError(
                f"Chameleon returned an error after {instruction!r}: {reply}"
            )
        return reply


class ChameleonUltra(Laser):
    """Control a Chameleon Ultra II over RS-232, with wavelengths in nm."""
    TUNING_RANGE = units.PositionRange(units.Position("680 nm"), units.Position("1080 nm"))

    def __init__(
        self,
        port: str,
        *,
        baudrate: int = 19_200,
        timeout: float = 2.0,
        type: str | None = None,
    ) -> None:
        super().__init__()
        self._controller = _Controller(port, baudrate, timeout)

    @property
    def wavelength(self) -> units.Position:
        reply = self._controller.query("?VW")
        if not reply.isdecimal():
            raise ChameleonProtocolError(f"Invalid wavelength reply: {reply!r}.")
        return units.Position(f"{reply} nm")

    def tune_wavelength(self, new_wavelength: units.Position) -> None:
        if not self.TUNING_RANGE.within_range(new_wavelength):
            raise ValueError("Wavelength must be from 680 to 1080 nm.")
        self._controller.command(f"WAVELENGTH={round(float(new_wavelength)*1e9)}")

    def turn_on(self) -> None:
        """Request laser operation with the physical keyswitch in ON."""
        self._controller.command("LASER=1")

    def turn_off(self) -> None:
        """Request standby."""
        self._controller.command("LASER=0")

    def disconnect(self) -> None:
        """Release the shared serial port."""
        self._controller.disconnect()


class ChameleonUltraShutter(Shutter):
    def __init__(self, laser: ChameleonUltra, *, type: str | None = None) -> None:
        super().__init__()
        if not isinstance(laser, ChameleonUltra):
            raise TypeError("ChameleonUltraShutter requires a ChameleonUltra laser.")
        self._controller = laser._controller

    def open(self) -> None:
        """Command the output shutter to open."""
        self._controller.command("SHUTTER=1")

    def close(self) -> None:
        """Command the output shutter to close."""
        self._controller.command("SHUTTER=0")

    @property
    def is_open(self) -> bool:
        """Return the shutter state reported by the laser."""
        reply = self._controller.query("?S")
        if reply not in {"0", "1"}:
            raise ChameleonProtocolError(f"Invalid shutter state reply: {reply!r}.")
        return reply == "1"
