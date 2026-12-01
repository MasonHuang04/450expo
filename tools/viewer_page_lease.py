"""Independent browser-page leases for the local serial viewers."""

from dataclasses import dataclass
import re
import time
from urllib.parse import parse_qs


PAGE_TIMEOUT_S = 6.0
PAGE_CLOSE_GRACE_S = 1.25
PAGE_ID_PATTERN = re.compile(r"[a-f0-9]{32}")


@dataclass(frozen=True)
class PageLease:
    expires_at: float
    closing: bool = False


class PageLeases:
    """Call under the viewer session lock."""

    def __init__(self, clock=time.monotonic):
        self.clock = clock
        self.leases = {}
        self.port_grace_until = 0.0

    def port_opened(self):
        now = self.clock()
        active_page = any(lease.expires_at > now for lease in self.leases.values())
        self.port_grace_until = now if active_page else now + PAGE_TIMEOUT_S

    def seen(self, page_id):
        if page_id is None:
            return
        lease = self.leases.get(page_id)
        if lease is None or not lease.closing:
            now = self.clock()
            self.leases[page_id] = PageLease(now + PAGE_TIMEOUT_S)
            self.port_grace_until = now

    def close(self, page_id):
        lease = self.leases.get(page_id)
        if lease is not None and not lease.closing:
            # Keep a reload's port open long enough for the new page to register.
            self.leases[page_id] = PageLease(self.clock() + PAGE_CLOSE_GRACE_S, closing=True)

    def release_due(self):
        now = self.clock()
        expired = [page for page, lease in self.leases.items() if now >= lease.expires_at]
        for page in expired:
            del self.leases[page]
        return not self.leases and now >= self.port_grace_until


def require_page_id(value):
    if not isinstance(value, str) or not PAGE_ID_PATTERN.fullmatch(value):
        raise ValueError("页面标识无效。")
    return value


def state_query(query_string, fetch_site):
    query = parse_qs(query_string, max_num_fields=4)
    try:
        revision = int(query.get("revision", ["-1"])[0])
    except ValueError:
        revision = -1
    page_id = query.get("page", [None])[0]
    if page_id is not None:
        return revision, require_page_id(page_id)
    # A tab loaded just before the backend update still has the old poll URL.
    return revision, "legacy" if fetch_site == "same-origin" else None
