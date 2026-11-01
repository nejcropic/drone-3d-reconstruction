"""Run a serial capture session without blocking the caller's main loop."""

from threading import Event, Thread

from .series import capture_series


class BackgroundCapture:
    """Own capture calls until joined; keep the drone open outside this context.

    Construction does nothing. Enter starts one worker. Exit requests a stop,
    joins it before drone cleanup, and propagates worker errors. Stop cannot
    interrupt an active photo transfer: its configured timeout still applies.
    Do not call capture/protocol/close methods on the same drone concurrently.
    This helper does not provide flight control or make SDK/native mixing safe.
    """

    def __init__(self, drone, output_dir, **settings):
        if "stop_event" in settings:
            raise ValueError("BackgroundCapture upravlja svoj stop_event.")
        self._drone = drone
        self._output_dir = output_dir
        self._settings = settings
        self._stop = Event()
        self._done = Event()
        self._thread = None
        self._results = None
        self._error = None

    @property
    def done(self):
        return self._done.is_set()

    def _run(self):
        try:
            self._results = capture_series(
                self._drone, self._output_dir, stop_event=self._stop, **self._settings)
        except BaseException as exc:
            self._error = exc
        finally:
            self._done.set()

    def start(self):
        if self._thread is not None:
            raise RuntimeError("Za novo serijo ustvari nov BackgroundCapture.")
        self._thread = Thread(target=self._run, name="drone-capture", daemon=False)
        self._thread.start()
        return self

    def stop(self):
        """Request stopping after the current transfer, without closing the drone."""
        self._stop.set()

    def wait(self, timeout=None):
        """Return completed results or propagate failure; timeout keeps worker alive."""
        if self._thread is None:
            raise RuntimeError("Najprej zaženi zajem.")
        self._thread.join(timeout)
        if not self.done:
            raise TimeoutError("Zajem v ozadju še poteka; povezava mora ostati odprta.")
        if self._error is not None:
            raise self._error
        return self._results

    def __enter__(self):
        return self.start()

    def __exit__(self, exc_type, exc, traceback):
        self.stop()
        try:
            self.wait()
        except BaseException:
            if exc_type is None:
                raise
        return False
