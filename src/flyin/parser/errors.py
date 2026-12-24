"""Error types raised during map file parsing."""


class ParseError(Exception):
    """A map parsing error associated with one source line."""

    def __init__(self, message: str, line: int) -> None:
        """Initialize an error with its cause and one-based line number."""
        if line <= 0:
            raise ValueError("parse error line numbers must be positive")
        self.message = message
        self.line = line
        super().__init__(f"line {line}: {message}")
