"""
Vehicle State Module

Represents the state of a vehicle at a point in time.
Immutable data class for simulation inputs.

Author: ADAS Testing Framework
"""

import time
from dataclasses import dataclass, field
from typing import Any, Dict, Optional


@dataclass
class VehicleState:
    """
    Represents the complete state of a vehicle at a timestamp.
    
    This is the primary data structure passed to ADAS controllers
    for evaluation. It contains all sensor-derived information.
    
    Attributes:
        speed_kmph: Vehicle speed in kilometers per hour.
        lane_offset_m: Lateral offset from lane center in meters.
                      Positive = right of center, Negative = left of center.
        object_distance_m: Distance to nearest object ahead in meters.
                          None indicates no object detected.
        timestamp: Unix timestamp when state was captured.
        scenario_id: Optional identifier for traceability.
    """
    speed_kmph: float
    lane_offset_m: float
    object_distance_m: Optional[float]
    timestamp: float = field(default_factory=time.time)
    scenario_id: Optional[str] = None
    
    def __post_init__(self) -> None:
        """Validate vehicle state values."""
        if self.speed_kmph < 0:
            raise ValueError(f"Speed cannot be negative: {self.speed_kmph}")
        
        if self.object_distance_m is not None and self.object_distance_m < 0:
            raise ValueError(f"Object distance cannot be negative: {self.object_distance_m}")
    
    def to_dict(self) -> Dict[str, Any]:
        """
        Convert vehicle state to dictionary.
        
        Returns:
            Dictionary representation of vehicle state.
        """
        return {
            "speed_kmph": self.speed_kmph,
            "lane_offset_m": self.lane_offset_m,
            "object_distance_m": self.object_distance_m,
            "timestamp": self.timestamp,
            "scenario_id": self.scenario_id
        }
    
    @classmethod
    def from_dict(cls, data: Dict[str, Any]) -> 'VehicleState':
        """
        Create VehicleState from dictionary.
        
        Args:
            data: Dictionary with vehicle state values.
            
        Returns:
            VehicleState instance.
        """
        return cls(
            speed_kmph=data["speed_kmph"],
            lane_offset_m=data["lane_offset_m"],
            object_distance_m=data.get("object_distance_m"),
            timestamp=data.get("timestamp", time.time()),
            scenario_id=data.get("scenario_id")
        )
    
    def is_moving(self, threshold_kmph: float = 5.0) -> bool:
        """
        Check if vehicle is moving above threshold.
        
        Args:
            threshold_kmph: Minimum speed to consider moving.
            
        Returns:
            True if vehicle is moving.
        """
        return self.speed_kmph >= threshold_kmph
    
    def has_object_ahead(self) -> bool:
        """
        Check if radar detected an object ahead.
        
        Returns:
            True if object detected.
        """
        return self.object_distance_m is not None
