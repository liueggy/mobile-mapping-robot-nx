"""Bounded, cancellation-safe execution of the read-only PCD loader."""
import asyncio
from typing import Callable


class PreviewLoader:
    def __init__(self, load: Callable, transform: Callable = lambda payload: payload):
        self._load = load
        self._transform = transform
        self._semaphore = asyncio.Semaphore(1)
        self._tasks = set()

    def _load_response(self, map_name: str, max_points: int):
        return self._transform(self._load(map_name, max_points=max_points))

    async def _run(self, map_name: str, max_points: int, started: asyncio.Event):
        # This task owns the slot until the worker actually finishes. A client
        # disconnect must not release it while its thread is still parsing.
        async with self._semaphore:
            started.set()
            return await asyncio.to_thread(self._load_response, map_name, max_points)

    def _finished(self, task):
        self._tasks.discard(task)
        if not task.cancelled():
            task.exception()  # Retrieve exceptions even if the caller disconnected.

    async def load(self, map_name: str, max_points: int = 100000):
        started = asyncio.Event()
        task = asyncio.create_task(self._run(map_name, max_points, started))
        self._tasks.add(task)
        task.add_done_callback(self._finished)
        try:
            return await asyncio.shield(task)
        except asyncio.CancelledError:
            # Both this flag and cancellation run on the same event loop. If
            # the slot is not acquired yet, no worker needs to be preserved.
            if not started.is_set():
                task.cancel()
            raise
