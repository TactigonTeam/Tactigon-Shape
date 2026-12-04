from dataclasses import dataclass
from datetime import datetime


@dataclass
class AuthPayload:
    jti: str
    issued_at: datetime
    expires_at: datetime
    modules: dict[str, bool]  # nome canonico -> abilitato
    