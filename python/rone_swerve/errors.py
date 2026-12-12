class SDKError(RuntimeError):
    """An actionable configuration, device, or lifecycle failure."""
    def __init__(self, message, details=None):
        super().__init__(message)
        self.details = details or {}


class ConfigError(SDKError, ValueError):
    pass


class TransportError(SDKError):
    pass


class CommissioningError(SDKError):
    pass
