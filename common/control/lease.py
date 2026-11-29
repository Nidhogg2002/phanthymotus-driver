"""An admitted output deadline follows the command through synchronous writers."""
from contextlib import contextmanager
from contextvars import ContextVar
from dataclasses import dataclass, field
from typing import Callable


class OutputLeaseExpired(ValueError):
    pass


@dataclass
class _OutputProgress:
    attempted: bool = False


@dataclass(frozen=True)
class OutputLease:
    expires_at_ms: float
    clock_ms: Callable[[], float]
    progress: _OutputProgress = field(default_factory=_OutputProgress, repr=False, compare=False)

    def remaining_ms(self):
        remaining = self.expires_at_ms - self.clock_ms()
        if remaining <= 0:
            raise OutputLeaseExpired("state evidence expired before output")
        return remaining


_current = ContextVar("control_output_lease", default=None)


def current_output_lease():
    return _current.get()


def check_output_lease():
    lease = current_output_lease()
    if lease is not None:
        lease.remaining_ms()


def begin_output_write():
    """Mark a possibly irreversible write in a multi-output apply callback."""
    lease = current_output_lease()
    if lease is not None:
        lease.remaining_ms()
        lease.progress.attempted = True


@contextmanager
def use_output_lease(lease):
    token = _current.set(lease)
    try:
        yield
    finally:
        _current.reset(token)
