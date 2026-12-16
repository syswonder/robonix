class CommandError(Exception):
    def __init__(self, status: int, detail: str):
        self.status = status
        super().__init__(detail)
