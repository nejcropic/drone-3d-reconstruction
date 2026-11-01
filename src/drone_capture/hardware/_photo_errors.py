"""Structured native-photo timeouts; subclasses preserve TimeoutError handling."""


class PhotoCaptureTimeout(TimeoutError):
    def __init__(self, message: str, diagnostics: dict):
        super().__init__(message)
        self.diagnostics = dict(diagnostics)


class PhotoConnectionTimeout(PhotoCaptureTimeout):
    """Native Tello connection did not become ready before its connection timeout."""
