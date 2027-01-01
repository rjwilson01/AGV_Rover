"""Copy standard input to the screen and to a file: command | python bin/tee.py <file>."""
import sys

with open(sys.argv[1], "wb") as log:
    for line in iter(sys.stdin.buffer.readline, b""):
        sys.stdout.buffer.write(line)
        sys.stdout.buffer.flush()
        log.write(line)
