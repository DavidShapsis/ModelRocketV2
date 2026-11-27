# Over-the-air update support for the rocket Pico.
# This file and main.py are the safety net: they can only be changed over USB.

import os, hashlib, binascii

UPDATE_PASS = "changeme123"   # must match UPDATE_PASS in the ground script, 16 chars max

PROTECTED = ("main.py", "updater.py", "boot.py")
MAX_SIZE = 65536
MAX_BOOTS = 3                 # roll back if new code reboots this many times without confirming

_MARK = "update_pending"      # files installed but not yet confirmed
_LAST = "last_update"         # files from the last confirmed update (for manual rollback)
_BOOTS = "update_boots"
_LOG = "update_log.txt"

def _exists(n):
    try:
        os.stat(n)
        return True
    except OSError:
        return False

def _rm(n):
    try:
        os.remove(n)
    except OSError:
        pass

def _read_list(p):
    try:
        with open(p) as f:
            return f.read().split()
    except OSError:
        return []

def _write_list(p, names):
    with open(p, "w") as f:
        f.write("\n".join(names))

def log(msg):
    try:
        with open(_LOG, "a") as f:
            f.write(msg + "\n")
    except OSError:
        pass
    print("[updater]", msg)

def hash8(data):
    return binascii.hexlify(hashlib.sha256(data).digest())[:8].decode()

def valid_name(name):
    return (name.endswith(".py") and "/" not in name and 3 < len(name) <= 18
            and name not in PROTECTED)

def pending():
    return _read_list(_MARK)

def install(name, data):
    """Write data as name. Keeps the previous version as name.bak."""
    tmp = name + ".new"
    try:
        with open(tmp, "wb") as f:
            f.write(data)
        with open(tmp, "rb") as f:
            if hash8(f.read()) != hash8(data):
                _rm(tmp)
                return "E:verify"
        pend = _read_list(_MARK)
        if name not in pend:
            # first install of this file since the last confirm: back up the known-good copy
            if _exists(name):
                _rm(name + ".bak")
                os.rename(name, name + ".bak")
            pend.append(name)
            _write_list(_MARK, pend)
        else:
            # already replaced once and not yet confirmed: keep the original .bak
            _rm(name)
        os.rename(tmp, name)
        _rm(_BOOTS)
        log("installed " + name + " (" + str(len(data)) + " bytes, " + hash8(data) + ")")
        return "OK"
    except OSError:
        _rm(tmp)
        return "E:fs"

def rollback():
    """Restore the .bak copies of the pending update, or of the last confirmed one."""
    names = _read_list(_MARK)
    from_pending = bool(names)
    if not names:
        names = _read_list(_LAST)
    for n in names:
        if _exists(n + ".bak"):
            _rm(n)
            os.rename(n + ".bak", n)
        elif from_pending:
            _rm(n)   # file was new in this update, so remove it
    _rm(_MARK)
    _rm(_LAST)
    _rm(_BOOTS)
    log("rolled back: " + (" ".join(names) if names else "nothing to roll back"))
    return names

def confirm():
    """Called by flight.py once the new code has run for a few seconds."""
    names = _read_list(_MARK)
    if names:
        _write_list(_LAST, names)
        _rm(_MARK)
        _rm(_BOOTS)
        log("confirmed " + " ".join(names))

def boot_check():
    """Called by main.py before running flight.py."""
    if not pending():
        return
    try:
        with open(_BOOTS) as f:
            n = int(f.read() or "0")
    except (OSError, ValueError):
        n = 0
    n += 1
    with open(_BOOTS, "w") as f:
        f.write(str(n))
    if n > MAX_BOOTS:
        log("new code rebooted {} times without confirming".format(n - 1))
        rollback()