"""Bound the board log independently of the SSH reader."""
import fcntl
import logging.handlers
import subprocess
import sys

job, command = sys.argv[1:]
lock = open(job + ".lock", "a")
fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
handler = logging.handlers.RotatingFileHandler(job + ".log", maxBytes=8388608, backupCount=3)
handler.doRollover()
logging.basicConfig(handlers=[handler], level=logging.INFO, format="%(message)s")
with subprocess.Popen(["bash", "-c", command], stdout=subprocess.PIPE, stderr=subprocess.STDOUT) as child:
    for line in child.stdout:
        logging.info(line.decode(errors="replace").rstrip())
