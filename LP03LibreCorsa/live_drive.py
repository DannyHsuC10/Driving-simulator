"""Schedule the existing manual driver against the browser session's wall clock."""

from threading import Condition, Thread
from time import perf_counter, sleep

from Vehicle14DOFLab.manual_drive import CONTROL_PERIOD

MAX_CATCH_UP_S = .12
NEUTRAL_GAMEPAD = (0., 0., 0.)


class LiveDriveLoop:
    def __init__(self, drive):
        self.drive = drive
        self.error = None
        self._condition = Condition()
        self._running = self._closed = False
        self._generation = 0
        self._keys = frozenset()
        self._gamepad = NEUTRAL_GAMEPAD
        self._thread = Thread(target=self._run, name="LP03 live physics", daemon=True)
        self._thread.start()

    def set_input(self, keys, gamepad=NEUTRAL_GAMEPAD):
        with self._condition:
            self._keys = frozenset(keys)
            self._gamepad = gamepad

    def resume(self):
        with self._condition:
            self._running = True
            self._condition.notify_all()

    def pause(self):
        with self._condition:
            self._running = False
            self._generation += 1
            self._keys = frozenset()
            self._gamepad = NEUTRAL_GAMEPAD
            self.drive.release_pedals()
            self._condition.notify_all()

    def close(self):
        with self._condition:
            self._closed = True
            self._condition.notify_all()
        self._thread.join()

    def wait_for_sample(self, row, timeout):
        with self._condition:
            self._condition.wait_for(lambda: self._closed or self.drive.rows[-1] is not row, timeout)

    def _run(self):
        generation, deadline = -1, 0.
        while True:
            with self._condition:
                self._condition.wait_for(lambda: self._closed or self._running)
                if self._closed:
                    return
                if generation != self._generation:
                    generation = self._generation
                    deadline = perf_counter() + CONTROL_PERIOD
                remaining = deadline - perf_counter()
                keys = self._keys
                gamepad = self._gamepad
            if remaining > 0.:
                # Python's Windows sleep uses a high-resolution timer. A timed
                # Condition wait can wake on a much coarser system tick.
                sleep(remaining)
                continue
            try:
                step = self.drive.next_step(keys, gamepad)
            except Exception as error:
                with self._condition:
                    if generation == self._generation and not self._closed:
                        self.error = error
                        self._running = False
                continue
            with self._condition:
                if self._running and generation == self._generation and not self._closed:
                    self.drive.commit(step)
                    self._condition.notify_all()
                    # Preserve phase through short overruns. Bound catch-up after longer stalls.
                    deadline = max(deadline + CONTROL_PERIOD, perf_counter() - MAX_CATCH_UP_S)
