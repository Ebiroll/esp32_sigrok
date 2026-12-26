#!/usr/bin/env python3
"""Use the scope over the USB cable, without Wi-Fi (ESP32-S3, for Linux and macOS).

    tools/usb_scope.py [/dev/ttyACM0]

Shows the log of the board. What you type goes to the board, so its Wi-Fi menu works too.
While this runs, connect DSRemote to 127.0.0.1, or PulseView to tcp-rigol/127.0.0.1/5556.
When the client disconnects, the log and the menu are back. Ctrl-C ends the program.
"""
import glob, os, select, socket, sys, termios, time, tty

ESC, SWITCHED, FAILED = b"\x01\x02", b"\x01\x02SCPI-ON\n", b"\x01\x02SCPI-NO\n"
PORTS = {5555: b"S", 5556: b"R"}


def open_serial(path):
    # Not with pyserial: how it sets DTR and RTS can reset the board
    fd = os.open(path, os.O_RDWR | os.O_NOCTTY)
    tty.setraw(fd)
    a = termios.tcgetattr(fd)
    a[2] = (a[2] | termios.CLOCAL) & ~termios.HUPCL
    termios.tcsetattr(fd, termios.TCSANOW, a)
    return fd


def show(data):
    sys.stdout.buffer.write(data)
    sys.stdout.flush()


def note(text):
    show(b"\r\n--- %s\r\n" % text.encode())


def write_all(fd, data):
    while data:
        data = data[os.write(fd, data):]


def switch(fd, letter):
    """To SCPI mode. Returns what already came from the server, None if it did not work."""
    write_all(fd, ESC + letter)
    seen, end = b"", time.time() + 3
    while time.time() < end:
        if select.select([fd], [], [], 0.2)[0]:
            seen += os.read(fd, 4096)
        for mark in (SWITCHED, FAILED):
            if mark in seen:
                text, rest = seen.split(mark, 1)
                show(text)
                return rest if mark == SWITCHED else None
    show(seen)
    return None


def serve(fd, conn, letter):
    first = switch(fd, letter)
    if first is None:
        note("The board does not answer. Is the firmware new enough, and has it started?")
        write_all(fd, ESC + b"T")
        return
    note("client connected")
    conn.sendall(first)
    alive = time.time()
    try:
        while True:
            ready = select.select([fd, conn], [], [], 0.5)[0]
            if fd in ready:
                conn.sendall(os.read(fd, 65536))
            if conn in ready:
                data = conn.recv(4096)
                if not data:
                    break
                write_all(fd, data)
            if time.time() - alive > 1:
                write_all(fd, ESC + b"K")
                alive = time.time()
    except ConnectionError:
        pass
    finally:
        write_all(fd, ESC + b"T")
        # What the board still sends for this client is of no use to anybody
        end = time.time() + 0.3
        while time.time() < end:
            if select.select([fd], [], [], 0.05)[0]:
                os.read(fd, 65536)
        note("client disconnected")


def main():
    if len(sys.argv) > 1 and sys.argv[1].startswith("-"):
        sys.exit(__doc__)
    found = sys.argv[1:] or sorted(glob.glob("/dev/serial/by-id/*Espressif_USB_JTAG*")
                                   + glob.glob("/dev/cu.usbmodem*")) or ["/dev/ttyACM0"]
    try:
        fd = open_serial(found[0])
    except OSError as e:
        sys.exit("Cannot open %s: %s" % (found[0], e.strerror))
    listeners = {}
    for port, letter in PORTS.items():
        s = socket.socket()
        s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            s.bind(("127.0.0.1", port))
        except OSError as e:
            sys.exit("Port %d: %s. Is this program, or the emulator, running already?" % (port, e.strerror))
        s.listen(1)
        listeners[s] = letter
    note("%s. Connect DSRemote to 127.0.0.1. Ctrl-C ends this program" % found[0])
    keyboard = [sys.stdin.fileno()] if sys.stdin.isatty() else []
    before = termios.tcgetattr(keyboard[0]) if keyboard else None
    try:
        if keyboard:
            tty.setcbreak(keyboard[0])
        while True:
            for r in select.select([fd, *listeners, *keyboard], [], [])[0]:
                if r == fd:
                    data = os.read(fd, 4096)
                    if not data:
                        raise OSError(0, "the board is gone")
                    show(data)
                elif r in listeners:
                    conn, _ = r.accept()
                    with conn:
                        conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                        serve(fd, conn, listeners[r])
                else:
                    write_all(fd, os.read(r, 256).replace(b"\x01", b""))
    except KeyboardInterrupt:
        pass
    except OSError as e:
        note("USB: %s" % (e.strerror or e))
    finally:
        if before:
            termios.tcsetattr(keyboard[0], termios.TCSADRAIN, before)
        print()


main()
