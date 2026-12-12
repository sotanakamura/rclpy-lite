"""Exceptions, named after their rclpy counterparts."""


class NotInitializedException(RuntimeError):
    """``init()`` was not called, or the context was already shut down."""


class InvalidHandle(RuntimeError):
    """A publisher, subscription or node was used after being destroyed."""


class InvalidNodeNameException(ValueError):
    pass


class InvalidNamespaceException(ValueError):
    pass


class InvalidTopicNameException(ValueError):
    pass
