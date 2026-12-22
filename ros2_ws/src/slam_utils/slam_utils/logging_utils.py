from typing import Optional


class Log:
    """
    Thin wrapper around an rclpy logger that prefixes messages for consistency.
    """

    def __init__(self, logger, prefix: Optional[str] = None):
        self._logger = logger
        self._prefix = prefix

    def _msg(self, msg: str) -> str:
        if self._prefix:
            return f'[{self._prefix}] {msg}'
        return msg

    def info(self, msg: str, **kwargs):
        self._logger.info(self._msg(msg), **kwargs)

    def warning(self, msg: str, **kwargs):
        self._logger.warning(self._msg(msg), **kwargs)

    warn = warning

    def error(self, msg: str, **kwargs):
        self._logger.error(self._msg(msg), **kwargs)

    def debug(self, msg: str, **kwargs):
        self._logger.debug(self._msg(msg), **kwargs)
