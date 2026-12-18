class Empty:
    class Request: ...
    class Response: ...

class SetBool:
    class Request:
        data: bool
        def __init__(self, *, data: bool = ...) -> None: ...

    class Response:
        message: str
        success: bool
