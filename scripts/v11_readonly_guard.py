"""Embedded in the packaged read-only entry only. Bind the handles to one survey."""
from contextlib import contextmanager, ExitStack
import hashlib
import os


def _open_deny_write(path):
    """Allow other readers (including the SDK loader), deny writes and deletion."""
    import _winapi
    import msvcrt
    share_read = 1
    handle = _winapi.CreateFile(str(path), _winapi.GENERIC_READ, share_read, 0, _winapi.OPEN_EXISTING, 0, 0)
    try:
        fd = msvcrt.open_osfhandle(handle, os.O_RDONLY | os.O_BINARY)
    except BaseException:
        _winapi.CloseHandle(handle)
        raise
    return os.fdopen(fd, 'rb', buffering=0)


@contextmanager
def locked_runtime(root, plan):
    # No metadata-only cache on systems without Windows mandatory sharing.
    if os.name != 'nt' or plan['survey'] != 'jog-jacobian':
        yield None
        return
    with ExitStack() as stack:
        locked = {}
        for name,expected in plan['runtime_hashes'].items():
            path = root / name
            stream = stack.enter_context(_open_deny_write(path))
            identity = os.fstat(stream.fileno())
            actual = hashlib.sha256(stream.read()).hexdigest()
            if not identity.st_ino or actual != expected:
                raise ValueError('kinematics_inputs_changed')
            locked[path] = (name, identity, actual)
        yield locked


def locked_hashes(paths, locked):
    if set(paths) != locked.keys():
        raise ValueError('kinematics_inventory_changed')
    results = {}
    for path,(name,identity,digest) in locked.items():
        current = path.stat()
        if (not os.path.samestat(identity,current) or current.st_size != identity.st_size
                or current.st_mtime_ns != identity.st_mtime_ns):
            raise ValueError('kinematics_inputs_changed')
        results[name] = digest
    return results
