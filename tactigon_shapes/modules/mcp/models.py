from dataclasses import dataclass, field

from tactigon_shapes.extensions.extension_config import ExtensionConfig

DEFAULT_ALLOWED_HOSTS = ["127.0.0.1:*", "localhost:*", "[::1]:*"]
DEFAULT_ALLOWED_ORIGINS = ["http://127.0.0.1:*", "http://localhost:*", "http://[::1]:*"]


@dataclass
class MCPConfig(ExtensionConfig):
    name: str = "Tactigon Shapes"
    instructions: str | None = None
    json_response: bool = True
    stateless: bool = False
    request_timeout: float = 60
    enable_dns_rebinding_protection: bool = True
    allowed_hosts: list[str] = field(default_factory=lambda: list(DEFAULT_ALLOWED_HOSTS))
    allowed_origins: list[str] = field(default_factory=lambda: list(DEFAULT_ALLOWED_ORIGINS))

    @classmethod
    def Default(cls) -> "MCPConfig":
        return cls()

    @classmethod
    def FromJSON(cls, json: dict) -> "MCPConfig":
        default = cls()
        return cls(
            name=json.get("name", default.name),
            instructions=json.get("instructions", default.instructions),
            json_response=json.get("json_response", default.json_response),
            stateless=json.get("stateless", default.stateless),
            request_timeout=json.get("request_timeout", default.request_timeout),
            enable_dns_rebinding_protection=json.get("enable_dns_rebinding_protection", default.enable_dns_rebinding_protection),
            allowed_hosts=json.get("allowed_hosts", default.allowed_hosts),
            allowed_origins=json.get("allowed_origins", default.allowed_origins),
        )

    def toJSON(self) -> dict:
        return {
            "name": self.name,
            "instructions": self.instructions,
            "json_response": self.json_response,
            "stateless": self.stateless,
            "request_timeout": self.request_timeout,
            "enable_dns_rebinding_protection": self.enable_dns_rebinding_protection,
            "allowed_hosts": self.allowed_hosts,
            "allowed_origins": self.allowed_origins,
        }

    def valid(self) -> bool:
        return bool(self.name) and self.request_timeout > 0
