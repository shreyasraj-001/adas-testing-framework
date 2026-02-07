"""
Forward Collision Warning Controller Module

Implements rule-based Forward Collision Warning (FCW) logic.
Evaluates vehicle state and determines if warning should activate.

Author: ADAS Testing Framework
"""

import time
from dataclasses import dataclass
from typing import Any, Dict, Optional, Tuple

from ..simulation.vehicle_state import VehicleState


@dataclass
class FCWResult:
    """
    Result of FCW evaluation.
    
    Attributes:
        is_active: Whether FCW warning is active.
        reason: Human-readable explanation of decision.
        decision_time_ms: Time taken to make decision.
        distance_m: Current object distance (if detected).
    """
    is_active: bool
    reason: str
    decision_time_ms: float
    distance_m: Optional[float] = None
    
    def to_dict(self) -> Dict[str, Any]:
        """Convert to dictionary."""
        return {
            "is_active": self.is_active,
            "reason": self.reason,
            "decision_time_ms": self.decision_time_ms,
            "distance_m": self.distance_m
        }


class FCWController:
    """
    Forward Collision Warning (FCW) Controller.
    
    Evaluates vehicle state and determines if collision warning
    should be activated based on configurable thresholds.
    
    Decision Logic:
    1. If feature is disabled → No warning
    2. If speed < min_speed → No warning (low speed maneuvers)
    3. If no object detected → No warning
    4. If distance > safe_distance → No warning (safe)
    5. If distance < safe_distance → Warning (collision risk)
    
    Example:
        controller = FCWController(config)
        result = controller.evaluate(vehicle_state)
        if result.is_active:
            print(f"Warning: {result.reason}")
    """
    
    def __init__(self, config: Any) -> None:
        """
        Initialize FCW controller.
        
        Args:
            config: ConfigLoader instance or dict with FCW configuration.
        """
        if hasattr(config, 'get'):
            # ConfigLoader instance
            self.enabled = config.get("features.fcw.enabled", True)
            self.min_speed = config.get("features.fcw.min_speed_kmph", 30)
            self.safe_distance = config.get("features.fcw.safe_distance_m", 50)
            self.reaction_time_ms = config.get("features.fcw.reaction_time_ms", 200)
        else:
            # Dictionary
            fcw = config.get("features", {}).get("fcw", {})
            self.enabled = fcw.get("enabled", True)
            self.min_speed = fcw.get("min_speed_kmph", 30)
            self.safe_distance = fcw.get("safe_distance_m", 50)
            self.reaction_time_ms = fcw.get("reaction_time_ms", 200)
    
    def evaluate(self, vehicle_state: VehicleState) -> FCWResult:
        """
        Evaluate vehicle state for collision risk.
        
        Args:
            vehicle_state: Current vehicle state from sensors.
            
        Returns:
            FCWResult with activation status and reason.
        """
        start_time = time.perf_counter()
        
        # Check if feature is enabled
        if not self.enabled:
            decision_time = (time.perf_counter() - start_time) * 1000
            return FCWResult(
                is_active=False,
                reason="FCW feature disabled",
                decision_time_ms=decision_time
            )
        
        # Check minimum speed requirement
        if vehicle_state.speed_kmph < self.min_speed:
            decision_time = (time.perf_counter() - start_time) * 1000
            return FCWResult(
                is_active=False,
                reason=f"Speed too low ({vehicle_state.speed_kmph:.1f} km/h < {self.min_speed} km/h)",
                decision_time_ms=decision_time
            )
        
        # Check if object detected
        if not vehicle_state.has_object_ahead():
            decision_time = (time.perf_counter() - start_time) * 1000
            return FCWResult(
                is_active=False,
                reason="No object detected ahead",
                decision_time_ms=decision_time
            )
        
        distance = vehicle_state.object_distance_m
        
        # Evaluate distance threshold
        if distance >= self.safe_distance:
            decision_time = (time.perf_counter() - start_time) * 1000
            return FCWResult(
                is_active=False,
                reason=f"Safe distance maintained ({distance:.1f}m >= {self.safe_distance}m)",
                decision_time_ms=decision_time,
                distance_m=distance
            )
        
        # Collision warning
        decision_time = (time.perf_counter() - start_time) * 1000
        return FCWResult(
            is_active=True,
            reason=f"Collision warning: Object at {distance:.1f}m (< {self.safe_distance}m safe distance)",
            decision_time_ms=decision_time,
            distance_m=distance
        )
    
    def evaluate_with_timing(
        self,
        vehicle_state: VehicleState
    ) -> Tuple[FCWResult, bool]:
        """
        Evaluate with timing constraint check.
        
        Args:
            vehicle_state: Current vehicle state.
            
        Returns:
            Tuple of (FCWResult, timing_ok).
        """
        result = self.evaluate(vehicle_state)
        timing_ok = result.decision_time_ms <= self.reaction_time_ms
        return result, timing_ok
    
    def calculate_ttc(self, vehicle_state: VehicleState) -> Optional[float]:
        """
        Calculate Time To Collision (TTC).
        
        Args:
            vehicle_state: Current vehicle state.
            
        Returns:
            TTC in seconds, or None if not applicable.
        """
        if not vehicle_state.has_object_ahead():
            return None
        
        if vehicle_state.speed_kmph <= 0:
            return None  # No closing speed
        
        # Convert km/h to m/s
        speed_ms = vehicle_state.speed_kmph / 3.6
        
        # Simple TTC calculation (assumes stationary object)
        ttc = vehicle_state.object_distance_m / speed_ms
        return round(ttc, 2)
    
    def get_config(self) -> Dict[str, Any]:
        """Get current controller configuration."""
        return {
            "enabled": self.enabled,
            "min_speed_kmph": self.min_speed,
            "safe_distance_m": self.safe_distance,
            "reaction_time_ms": self.reaction_time_ms
        }
