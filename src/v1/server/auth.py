import hashlib
import hmac
import json
from pathlib import Path

PASSWORD_FILE = Path.home() / "Tank_bot" / ".dashboard-password"

def verify_password(password):
    if not isinstance(password, str) or not 6 <= len(password) <= 256:
        return False

    data = json.loads(PASSWORD_FILE.read_text())

    digest = hashlib.scrypt(
        password.encode(),
        salt=bytes.fromhex(data["salt"]),
        n=2**15,
        r=8,
        p=1,
        maxmem=67108864
    )

    return hmac.compare_digest(
        digest.hex(),
        data["hash"]
    )
