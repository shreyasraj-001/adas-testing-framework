"""
Lane Departure Warning Controller Module

Implements rule-based Lane Departure Warning (LDW) logic.
Evaluates vehicle state and determines if warning should activate.

Author: ADAS Testing Framework
"""

import time
from dataclasses import dataclass
from typing import Any, Dict, Optional, Tuple

from ..simulation.vehicle_state import VehicleState


@dataclass
class LDWResult:
    """
    Result of LDW evaluation.
    
    Attributes:
        is_active: Whether LDW warning is active.
        reason: Human-readable explanation of decision.
        decision_time_ms: Time taken to make decision.
        direction: Direction of departure (left, right, or none).
    """
    is_active: bool
    reason: str
    decision_time_ms: float
    direction: Optional[str] = None
    
    def to_dict(self) -> Dict[str, Any]:
        """Convert to dictionary."""
        return {
            "is_active": self.is_active,
            "reason": self.reason,
            "decision_time_ms": self.decision_time_ms,
            "direction": self.direction
        }


class LDWController:
    """
    Lane Departure Warning (LDW) Controller.
    
    Evaluates vehicle state and determines if lane departure warning
    should be activated based on configurable thresholds.
    
    Decision Logic:
    1. If feature is disabled → No warning
    2. If speed < min_speed → No warning (too slow for highway)
    3. If |lane_offset| <= threshold → No warning (within lane)
    4. If |lane_offset| > threshold → Warning (lane departure detected)
    
    Example:
        controller = LDWController(config)
        result = controller.evaluate(vehicle_state)
        if result.is_active:
            print(f"Warning: {result.reason}")
    """
    
    def __init__(self, config: Any) -> None:
        """
        Initialize LDW controller.
        
        Args:
            config: ConfigLoader instance or dict with LDW configuration.
        """
        if hasattr(config, 'get'):
            # ConfigLoader instance
            self.enabled = config.get("features.ldw.enabled", True)
            self.min_speed = config.get("features.ldw.min_speed_kmph", 60)
            self.threshold = config.get("features.ldw.lane_offset_threshold_m", 0.5)
            self.activation_delay_ms = config.get("features.ldw.activation_delay_ms", 100)
        else:
            # Dictionary
            ldw = config.get("features", {}).get("ldw", {})
            self.enabled = ldw.get("enabled", True)
            self.min_speed = ldw.get("min_speed_kmph", 60)
            self.threshold = ldw.get("lane_offset_threshold_m", 0.5)
            self.activation_delay_ms = ldw.get("activation_delay_ms", 100)
    
    def evaluate(self, vehicle_state: VehicleState) -> LDWResult:
        """
        Evaluate vehicle state for lane departure.
        
        Args:
            vehicle_state: Current vehicle state from sensors.
            
        Returns:
            LDWResult with activation status and reason.
        """
        start_time = time.perf_counter()
        
        # Check if feature is enabled
        if not self.enabled:
            decision_time = (time.perf_counter() - start_time) * 1000
            return LDWResult(
                is_active=False,
                reason="LDW feature disabled",
                decision_time_ms=decision_time
            )
        
        # Check minimum speed requirement
        if vehicle_state.speed_kmph < self.min_speed:
            decision_time = (time.perf_counter() - start_time) * 1000
            return LDWResult(
                is_active=False,
                reason=f"Speed too low ({vehicle_state.speed_kmph:.1f} km/h < {self.min_speed} km/h)",
                decision_time_ms=decision_time
            )
        
        # Evaluate lane offset
        offset = vehicle_state.lane_offset_m
        abs_offset = abs(offset)
        
        if abs_offset <= self.threshold:
            decision_time = (time.perf_counter() - start_time) * 1000
            return LDWResult(
                is_active=False,
                reason=f"Within lane (offset {offset:.2f}m <= threshold {self.threshold}m)",
                decision_time_ms=decision_time
            )
        
        # Lane departure detected
        direction = "right" if offset > 0 else "left"
        decision_time = (time.perf_counter() - start_time) * 1000
        
        return LDWResult(
            is_active=True,
            reason=f"Lane departure detected ({direction}, offset {abs_offset:.2f}m > threshold {self.threshold}m)",
            decision_time_ms=decision_time,
            direction=direction
        )
    
    def evaluate_with_timing(
        self,
        vehicle_state: VehicleState
    ) -> Tuple[LDWResult, bool]:
        """
        Evaluate with timing constraint check.
        
        Args:
            vehicle_state: Current vehicle state.
            
        Returns:
            Tuple of (LDWResult, timing_ok).
        """
        result = self.evaluate(vehicle_state)
        timing_ok = result.decision_time_ms <= self.activation_delay_ms
        return result, timing_ok
    
    def get_config(self) -> Dict[str, Any]:
        """Get current controller configuration."""
        return {
            "enabled": self.enabled,
            "min_speed_kmph": self.min_speed,
            "lane_offset_threshold_m": self.threshold,
            "activation_delay_ms": self.activation_delay_ms
        }
