"""Define file and parameter errors with the HTTP status used by error_wrapper."""


class InvalidPath(Exception):
    """Exception raised when a path is not valid."""

    def __init__(self, msg):
        self.message = f"Path: {msg} is invalid."
        super().__init__(self.message)
        self.error_code = 403

    def __str__(self):
        return f"{self.message}"


class ParameterInvalid(Exception):
    """Exception raised when a parameter is not passed correctly."""

    def __init__(self, msg):
        self.message = f"Parameter {msg} is required."
        super().__init__(self.message)
        self.error_code = 400

    def __str__(self):
        return f"{self.message}"


class ResourceAlreadyExists(Exception):
    """Exception raised for finding a resource that already exists."""

    def __init__(self, msg):
        self.message = f"{msg} already exists"
        super().__init__(self.message)
        self.error_code = 409

    def __str__(self):
        return f"{self.message}"


class ResourceAlreadyExistsHelpers(Exception):
    """A project path conflicts with a helper in a language template (412)."""

    def __init__(self, msg):
        self.message = f"{msg} already exists in the helpers"
        super().__init__(self.message)
        self.error_code = 412

    def __str__(self):
        return f"{self.message}"


class ResourceNotExists(Exception):
    """Exception raised for not finding a resource."""

    def __init__(self, msg):
        self.message = f"{msg} does not exist"
        super().__init__(self.message)
        self.error_code = 404

    def __str__(self):
        return f"{self.message}"


class BinaryNotSupported(Exception):
    """The text reader could not open or decode the file (415)."""

    def __init__(self, msg):
        self.message = f"Reading {msg} is not supported"
        super().__init__(self.message)
        self.error_code = 415

    def __str__(self):
        return f"{self.message}"
