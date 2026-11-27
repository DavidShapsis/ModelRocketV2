# Launcher. Runs flight.py and rolls back a bad over-the-air update.
# This file can only be changed over USB.

import sys, time, machine
import updater

updater.boot_check()

try:
    import flight
except Exception as e:
    sys.print_exception(e)
    if updater.pending():
        try:
            with open("update_fail.txt", "w") as f:
                sys.print_exception(e, f)
        except OSError:
            pass
        updater.log("new code crashed during startup, rolling back")
        updater.rollback()
        time.sleep(1)
        machine.reset()