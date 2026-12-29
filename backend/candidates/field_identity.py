"""Ordered metadata check. Workers only read files, never call the SDK."""
from concurrent.futures import ThreadPoolExecutor


_pool = ThreadPoolExecutor(max_workers=4, thread_name_prefix="field-stat")


def scan_metadata(paths, metadata, pool=_pool):
    # Each check waits for a complete fresh scan. Preserve the launch order
    # (including duplicates) and propagate a failed stat before native entry.
    if len(paths) < 4:
        return metadata(paths)
    width = (len(paths) + 3) // 4
    batches = (paths[i:i+width] for i in range(0, len(paths), width))
    return [item for rows in pool.map(metadata, batches) for item in rows]
