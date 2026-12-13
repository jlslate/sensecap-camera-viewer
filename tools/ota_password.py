"""
Supplies the over-the-air update password to both the firmware build and the
espota upload, without it ever being committed.

The password lives in ota_password.txt at the project root, which is
gitignored. The first build on a machine without that file generates a random
one and writes it there. Keep the file: firmware built with this password only
accepts OTA uploads that present it, so losing the file means the next update
has to go over USB (which then bakes in the new password).

A device flashed from a different machine (or before this file existed) has a
different password, or no OTA at all: flash it over USB once from here.
"""
Import("env")  # noqa: F821

import os
import secrets

path = os.path.join(env.subst("$PROJECT_DIR"), "ota_password.txt")

if os.path.exists(path):
    with open(path) as f:
        password = f.read().strip()
else:
    password = ""

if not password:
    password = secrets.token_urlsafe(18)
    with open(path, "w") as f:
        f.write(password + "\n")
    print("[ota] generated a new OTA password in ota_password.txt")

env.Append(CPPDEFINES=[("OTA_PASSWORD", env.StringifyMacro(password))])

# Only the espota uploader takes --auth; passing it to esptool (USB) would
# make that upload fail.
if env.GetProjectOption("upload_protocol", "") == "espota":
    env.Append(UPLOAD_FLAGS=["--auth=" + password])
