"""
src/utils/logger.py
====================
Simple Logger for the Navigation System.
Logs events to console and to a log file in outputs/.
"""

import os
import time
from datetime import datetime


class Logger:
    """Lightweight logger for simulation events."""

    def __init__(self, log_file="outputs/navigation_log.txt"):
        os.makedirs("outputs", exist_ok=True)
        self.log_file = log_file

    def log(self, message):
        timestamp = datetime.now().strftime("%H:%M:%S")
        entry     = f"[{timestamp}] {message}"
        print(entry)
        with open(self.log_file, "a") as f:
            f.write(entry + "\n")

    def log_path(self, path):
        self.log(f"Path computed: {len(path)} steps")
        with open(self.log_file, "a") as f:
            f.write(f"Full path: {path}\n")

    def log_separator(self):
        sep = "=" * 60
        print(sep)
        with open(self.log_file, "a") as f:
            f.write(sep + "\n")
