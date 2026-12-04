# Set the core's global time to this machine's current UTC time.
import time

cmd(f"USAGI SET_TIME with UNIX_US {time.time_ns() // 1000}")
