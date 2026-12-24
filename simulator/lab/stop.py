# SPDX-License-Identifier: AGPL-3.0-or-later
"""Request the same graceful shutdown as the browser, from inside the container."""
from urllib.request import Request, urlopen

origin = "http://127.0.0.1:8765"
request = Request(origin + "/stop", data=b"", headers={"Origin": origin, "X-Lab": "0" * 32})
with urlopen(request, timeout=4) as response:
    print("Stopping Analog Lab after any active comparison finishes.")
