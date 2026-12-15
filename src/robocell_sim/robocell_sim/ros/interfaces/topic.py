"""Topic of ROS 2."""

from typing import Protocol


class Topic(Protocol):
    """Topic that carries messages of one type to whoever subscribes."""

    def publish(self, message: object, /) -> None:
        """Send one message to every subscriber of the topic."""
        ...


class Diagnostic(Topic, Protocol):
    """A topic whose messages are only needed while someone is listening."""

    def get_subscription_count(self) -> int:
        """Count the current subscribers."""
        ...
