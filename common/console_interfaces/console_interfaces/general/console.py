"""Connect the Python process streams to the exercise console."""

import os
import sys


def start_console():
    """Redirect stdin, stdout and stderr to the selected pseudo-terminal.

    The console uses the highest numbered entry in /dev/pts after skipping
    the last directory entry. All three streams are opened for writing.
    """
    fds = os.listdir("/dev/pts/")
    console_fd = str(max(map(int, fds[:-1])))

    sys.stderr = open("/dev/pts/" + console_fd, "w")
    sys.stdout = open("/dev/pts/" + console_fd, "w")
    sys.stdin = open("/dev/pts/" + console_fd, "w")


def close_console():
    """Close all three streams without restoring the original streams."""
    sys.stderr.close()
    sys.stdout.close()
    sys.stdin.close()
