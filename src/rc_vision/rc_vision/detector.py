"""Team template. Implement model inference without ROS or motor commands."""
from dataclasses import dataclass

@dataclass(frozen=True)
class Detection:
    confidence: float
    center_u: float
    center_v: float

def detect(image) -> Detection | None:
    """Return an RC car observation or None. Stub never claims detection."""
    return None
