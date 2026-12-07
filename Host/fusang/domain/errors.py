class FusangError(Exception):
    code = "fusang"

    def __init__(self, message, **details):
        super().__init__(message)
        self.details = details

    def as_dict(self):
        return {"code": self.code, "message": str(self), **self.details}


class ConfigError(FusangError):
    code = "config"


class SchemaError(FusangError):
    code = "schema"


class PreflightError(FusangError):
    code = "preflight"


class RpcError(FusangError):
    code = "rpc"

    def __init__(self, message, *, result=None, **details):
        super().__init__(message, result=result, **details)
        self.result = result


class TransportError(FusangError):
    code = "transport"


class BusBusyError(TransportError):
    code = "bus_busy"


class StopRequestedError(FusangError):
    code = "stop_requested"
