"""
Sensor Simulator Module

Simulates camera and radar sensors with noise, failures, and delays.
Provides SensorFusion for combining sensor inputs into vehicle state.

Author: ADAS Testing Framework
"""

import random
import time
from dataclasses import dataclass
from typing import Any, Dict, Optional, Tuple

from .vehicle_state import VehicleState


@dataclass
class SensorReading:
    """
    Represents a single sensor reading.
    
    Attributes:
        value: Measured value (may include noise).
        is_valid: Whether reading is valid (not a failure).
        timestamp: When reading was taken.
        sensor_type: Type of sensor (camera, radar).
    """
    value: Optional[float]
    is_valid: bool
    timestamp: float
    sensor_type: str
    
    def to_dict(self) -> Dict[str, Any]:
        """Convert to dictionary."""
        return {
            "value": self.value,
            "is_valid": self.is_valid,
            "timestamp": self.timestamp,
            "sensor_type": self.sensor_type
        }


class CameraSensor:
    """
    Simulates a lane detection camera sensor.
    
    Detects lane markings and computes lateral offset from lane center.
    Can simulate measurement noise and sensor failures.
    
    Attributes:
        noise_enabled: Whether to add measurement noise.
        max_noise_percent: Maximum noise as percentage of value.
        failure_rate: Probability of sensor failure per reading.
    """
    
    def __init__(
        self,
        noise_enabled: bool = True,
        max_noise_percent: float = 5.0,
        failure_rate: float = 0.02
    ) -> None:
        """
        Initialize camera sensor.
        
        Args:
            noise_enabled: Enable measurement noise.
            max_noise_percent: Maximum noise percentage.
            failure_rate: Probability of failure (0-1).
        """
        self.noise_enabled = noise_enabled
        self.max_noise_percent = max_noise_percent
        self.failure_rate = failure_rate
        self._last_reading: Optional[SensorReading] = None
    
    def get_lane_offset(
        self,
        true_offset: float,
        simulate_failure: bool = True
    ) -> SensorReading:
        """
        Get lane offset reading from camera.
        
        Args:
            true_offset: Actual lane offset in meters.
            simulate_failure: Whether to simulate random failures.
            
        Returns:
            SensorReading with measured offset.
        """
        timestamp = time.time()
        
        # Simulate sensor failure
        if simulate_failure and random.random() < self.failure_rate:
            reading = SensorReading(
                value=None,
                is_valid=False,
                timestamp=timestamp,
                sensor_type="camera"
            )
            self._last_reading = reading
            return reading
        
        # Calculate measured value with noise
        measured = true_offset
        if self.noise_enabled:
            # Add noise proportional to value, with minimum noise floor
            noise_magnitude = max(abs(true_offset) * (self.max_noise_percent / 100), 0.01)
            noise = random.uniform(-noise_magnitude, noise_magnitude)
            measured = true_offset + noise
        
        reading = SensorReading(
            value=round(measured, 3),
            is_valid=True,
            timestamp=timestamp,
            sensor_type="camera"
        )
        self._last_reading = reading
        return reading
    
    def get_last_reading(self) -> Optional[SensorReading]:
        """Get the most recent reading."""
        return self._last_reading


class RadarSensor:
    """
    Simulates a forward-looking radar sensor.
    
    Detects objects ahead and measures distance.
    Can simulate measurement noise and sensor failures.
    
    Attributes:
        noise_enabled: Whether to add measurement noise.
        max_noise_percent: Maximum noise as percentage of value.
        failure_rate: Probability of sensor failure per reading.
        max_range_m: Maximum detection range in meters.
    """
    
    def __init__(
        self,
        noise_enabled: bool = True,
        max_noise_percent: float = 5.0,
        failure_rate: float = 0.02,
        max_range_m: float = 200.0
    ) -> None:
        """
        Initialize radar sensor.
        
        Args:
            noise_enabled: Enable measurement noise.
            max_noise_percent: Maximum noise percentage.
            failure_rate: Probability of failure (0-1).
            max_range_m: Maximum detection range.
        """
        self.noise_enabled = noise_enabled
        self.max_noise_percent = max_noise_percent
        self.failure_rate = failure_rate
        self.max_range_m = max_range_m
        self._last_reading: Optional[SensorReading] = None
    
    def get_object_distance(
        self,
        true_distance: Optional[float],
        simulate_failure: bool = True
    ) -> SensorReading:
        """
        Get distance to object ahead.
        
        Args:
            true_distance: Actual distance in meters (None if no object).
            simulate_failure: Whether to simulate random failures.
            
        Returns:
            SensorReading with measured distance.
        """
        timestamp = time.time()
        
        # Simulate sensor failure
        if simulate_failure and random.random() < self.failure_rate:
            reading = SensorReading(
                value=None,
                is_valid=False,
                timestamp=timestamp,
                sensor_type="radar"
            )
            self._last_reading = reading
            return reading
        
        # No object detected
        if true_distance is None or true_distance > self.max_range_m:
            reading = SensorReading(
                value=None,
                is_valid=True,
                timestamp=timestamp,
                sensor_type="radar"
            )
            self._last_reading = reading
            return reading
        
        # Calculate measured value with noise
        measured = true_distance
        if self.noise_enabled:
            # Add noise proportional to distance
            noise_magnitude = true_distance * (self.max_noise_percent / 100)
            noise = random.uniform(-noise_magnitude, noise_magnitude)
            measured = max(0, true_distance + noise)
        
        reading = SensorReading(
            value=round(measured, 1),
            is_valid=True,
            timestamp=timestamp,
            sensor_type="radar"
        )
        self._last_reading = reading
        return reading
    
    def get_last_reading(self) -> Optional[SensorReading]:
        """Get the most recent reading."""
        return self._last_reading


class SensorFusion:
    """
    Combines sensor inputs to produce vehicle state.
    
    Fuses camera and radar data, handles sensor failures,
    and produces consistent vehicle state for ADAS evaluation.
    
    Example:
        fusion = SensorFusion(camera, radar)
        state = fusion.get_vehicle_state(scenario)
    """
    
    def __init__(
        self,
        camera: CameraSensor,
        radar: RadarSensor
    ) -> None:
        """
        Initialize sensor fusion.
        
        Args:
            camera: Camera sensor instance.
            radar: Radar sensor instance.
        """
        self.camera = camera
        self.radar = radar
        self._last_camera_reading: Optional[SensorReading] = None
        self._last_radar_reading: Optional[SensorReading] = None
    
    def get_vehicle_state(
        self,
        scenario: Dict[str, Any],
        simulate_failures: bool = True
    ) -> Tuple[VehicleState, Dict[str, Any]]:
        """
        Convert scenario to vehicle state with simulated sensors.
        
        Args:
            scenario: Dictionary with speed_kmph, lane_offset_m, object_distance_m.
            simulate_failures: Whether to simulate sensor failures.
            
        Returns:
            Tuple of (VehicleState, sensor_output_dict).
        """
        # Get sensor readings
        camera_reading = self.camera.get_lane_offset(
            scenario.get("lane_offset_m", 0),
            simulate_failure=simulate_failures
        )
        radar_reading = self.radar.get_object_distance(
            scenario.get("object_distance_m"),
            simulate_failure=simulate_failures
        )
        
        self._last_camera_reading = camera_reading
        self._last_radar_reading = radar_reading
        
        # Build vehicle state from sensor readings
        # Use last valid reading if current reading failed
        lane_offset = camera_reading.value
        if lane_offset is None and self._last_camera_reading is not None:
            lane_offset = self._last_camera_reading.value
        
        object_distance = radar_reading.value
        if not radar_reading.is_valid and self._last_radar_reading is not None:
            object_distance = self._last_radar_reading.value
        
        # Speed comes directly from scenario (simulated from vehicle CAN)
        speed = scenario.get("speed_kmph", 0)
        
        state = VehicleState(
            speed_kmph=speed,
            lane_offset_m=lane_offset if lane_offset is not None else 0,
            object_distance_m=object_distance,
            scenario_id=scenario.get("scenario_id")
        )
        
        sensor_output = {
            "camera": camera_reading.to_dict(),
            "radar": radar_reading.to_dict()
        }
        
        return state, sensor_output
    
    @classmethod
    def from_config(cls, config: Dict[str, Any]) -> 'SensorFusion':
        """
        Create SensorFusion from configuration.
        
        Args:
            config: Simulation configuration dictionary.
            
        Returns:
            Configured SensorFusion instance.
        """
        noise_enabled = config.get("sensor_noise_enabled", True)
        max_noise = config.get("max_noise_percentage", 5.0)
        failure_rate = config.get("sensor_failure_rate", 0.02)
        
        camera = CameraSensor(
            noise_enabled=noise_enabled,
            max_noise_percent=max_noise,
            failure_rate=failure_rate
        )
        
        radar = RadarSensor(
            noise_enabled=noise_enabled,
            max_noise_percent=max_noise,
            failure_rate=failure_rate
        )
        
        return cls(camera, radar)


class DeterministicSensorFusion(SensorFusion):
    """
    Deterministic sensor fusion without noise or failures.
    
    Useful for testing where exact values are needed.
    """
    
    def __init__(self) -> None:
        """Initialize with deterministic sensors."""
        camera = CameraSensor(noise_enabled=False, failure_rate=0)
        radar = RadarSensor(noise_enabled=False, failure_rate=0)
        super().__init__(camera, radar)
    
    def get_vehicle_state(
        self,
        scenario: Dict[str, Any],
        simulate_failures: bool = False
    ) -> Tuple[VehicleState, Dict[str, Any]]:
        """Get vehicle state with exact values from scenario."""
        return super().get_vehicle_state(scenario, simulate_failures=False)
