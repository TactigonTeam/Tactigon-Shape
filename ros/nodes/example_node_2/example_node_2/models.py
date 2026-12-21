from dataclasses import dataclass

@dataclass
class ExampleConfig2:
    debug: bool = False
    subscription_topic: str = "example2_subscription"
    publish_topic: str = "example2_publish"

    @classmethod
    def FromJSON(cls, json: dict):
        return cls(
            json.get("debug", False),
            json.get("subscription_topic", "example2_subscription"),
            json.get("publish_topic", "example2_publish"),
        )
    
    def toJSON(self) -> dict:
        return dict(
            debug=self.debug,
            subscription_topic=self.subscription_topic,
            publish_topic=self.publish_topic,
        )