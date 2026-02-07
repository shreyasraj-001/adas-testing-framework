"""
LDW Functional Tests

Tests for Lane Departure Warning functionality.
Validates LDW activation under various scenarios.

Author: ADAS Testing Framework
"""

import pytest
import time
from typing import List

from src.simulation.vehicle_state import VehicleState
from src.adas_logic.ldw_controller import LDWController, LDWResult
from src.utils.dataset_generator import Scenario


class TestLDWNormalDriving:
    """Tests for LDW behavior during normal driving (no triggers expected)."""
    
    @pytest.mark.functional
    @pytest.mark.ldw
    def test_ldw_inactive_when_within_lane(
        self,
        ldw_controller: LDWController,
        vehicle_state_factory
    ):
        """LDW should not trigger when vehicle is centered in lane."""
        state = vehicle_state_factory(
            speed_kmph=80,
            lane_offset_m=0.1,
            object_distance_m=100
        )
        
        result = ldw_controller.evaluate(state)
        
        assert not result.is_active, f"LDW should not trigger: {result.reason}"
        assert "Within lane" in result.reason
    
    @pytest.mark.functional
    @pytest.mark.ldw
    def test_ldw_inactive_at_threshold(
        self,
        ldw_controller: LDWController,
        config,
        vehicle_state_factory
    ):
        """LDW should not trigger when exactly at threshold (boundary is exclusive)."""
        threshold = config.get("features.ldw.lane_offset_threshold_m")
        state = vehicle_state_factory(
            speed_kmph=80,
            lane_offset_m=threshold,  # Exactly at threshold
            object_distance_m=100
        )
        
        result = ldw_controller.evaluate(state)
        
        assert not result.is_active, f"LDW should not trigger at threshold: {result.reason}"
    
    @pytest.mark.functional
    @pytest.mark.ldw
    @pytest.mark.parametrize("offset", [-0.4, -0.2, 0, 0.2, 0.4])
    def test_ldw_inactive_for_safe_offsets(
        self,
        ldw_controller: LDWController,
        vehicle_state_factory,
        offset: float
    ):
        """LDW should not trigger for offsets within safe range."""
        state = vehicle_state_factory(
            speed_kmph=90,
            lane_offset_m=offset,
            object_distance_m=100
        )
        
        result = ldw_controller.evaluate(state)
        
        assert not result.is_active, f"LDW should not trigger for offset {offset}m"


class TestLDWTrigger:
    """Tests for LDW trigger conditions."""
    
    @pytest.mark.functional
    @pytest.mark.ldw
    def test_ldw_active_right_departure(
        self,
        ldw_controller: LDWController,
        vehicle_state_factory
    ):
        """LDW should trigger for right lane departure."""
        state = vehicle_state_factory(
            speed_kmph=80,
            lane_offset_m=0.7,  # Right deviation > threshold
            object_distance_m=100
        )
        
        result = ldw_controller.evaluate(state)
        
        assert result.is_active, f"LDW should trigger for right departure: {result.reason}"
        assert result.direction == "right"
        assert "departure detected" in result.reason.lower()
    
    @pytest.mark.functional
    @pytest.mark.ldw
    def test_ldw_active_left_departure(
        self,
        ldw_controller: LDWController,
        vehicle_state_factory
    ):
        """LDW should trigger for left lane departure."""
        state = vehicle_state_factory(
            speed_kmph=80,
            lane_offset_m=-0.7,  # Left deviation > threshold
            object_distance_m=100
        )
        
        result = ldw_controller.evaluate(state)
        
        assert result.is_active, f"LDW should trigger for left departure: {result.reason}"
        assert result.direction == "left"
        assert "departure detected" in result.reason.lower()
    
    @pytest.mark.functional
    @pytest.mark.ldw
    @pytest.mark.parametrize("offset", [0.51, 0.6, 0.8, 1.0])
    def test_ldw_active_for_large_offsets(
        self,
        ldw_controller: LDWController,
        vehicle_state_factory,
        offset: float
    ):
        """LDW should trigger for offsets beyond threshold."""
        state = vehicle_state_factory(
            speed_kmph=80,
            lane_offset_m=offset,
            object_distance_m=100
        )
        
        result = ldw_controller.evaluate(state)
        
        assert result.is_active, f"LDW should trigger for offset {offset}m"


class TestLDWSpeedRequirements:
    """Tests for LDW speed requirements."""
    
    @pytest.mark.functional
    @pytest.mark.ldw
    def test_ldw_inactive_below_min_speed(
        self,
        ldw_controller: LDWController,
        config,
        vehicle_state_factory
    ):
        """LDW should not trigger below minimum speed even with lane departure."""
        min_speed = config.get("features.ldw.min_speed_kmph")
        state = vehicle_state_factory(
            speed_kmph=min_speed - 5,  # Below minimum
            lane_offset_m=0.8,  # Would trigger if speed was OK
            object_distance_m=100
        )
        
        result = ldw_controller.evaluate(state)
        
        assert not result.is_active, f"LDW should not trigger below min speed: {result.reason}"
        assert "Speed too low" in result.reason
    
    @pytest.mark.functional
    @pytest.mark.ldw
    def test_ldw_active_at_min_speed(
        self,
        ldw_controller: LDWController,
        config,
        vehicle_state_factory
    ):
        """LDW should trigger at exactly minimum speed with lane departure."""
        min_speed = config.get("features.ldw.min_speed_kmph")
        state = vehicle_state_factory(
            speed_kmph=min_speed,  # Exactly at minimum
            lane_offset_m=0.6,  # Beyond threshold
            object_distance_m=100
        )
        
        result = ldw_controller.evaluate(state)
        
        assert result.is_active, f"LDW should trigger at min speed with offset: {result.reason}"
    
    @pytest.mark.functional
    @pytest.mark.ldw
    @pytest.mark.parametrize("speed", [0, 10, 30, 50, 59])
    def test_ldw_inactive_low_speeds(
        self,
        ldw_controller: LDWController,
        vehicle_state_factory,
        speed: float
    ):
        """LDW should never trigger at low speeds."""
        state = vehicle_state_factory(
            speed_kmph=speed,
            lane_offset_m=1.0,  # Large offset
            object_distance_m=100
        )
        
        result = ldw_controller.evaluate(state)
        
        assert not result.is_active, f"LDW should not trigger at {speed} km/h"


class TestLDWFeatureControl:
    """Tests for LDW feature enable/disable."""
    
    @pytest.mark.functional
    @pytest.mark.ldw
    def test_ldw_disabled_no_trigger(self, config, vehicle_state_factory):
        """LDW should not trigger when feature is disabled."""
        # Create a simple wrapper that mimics ConfigLoader behavior
        class DisabledConfig:
            def get(self, key, default=None):
                if key == "features.ldw.enabled":
                    return False
                if key == "features.ldw.min_speed_kmph":
                    return 60
                if key == "features.ldw.lane_offset_threshold_m":
                    return 0.5
                if key == "features.ldw.activation_delay_ms":
                    return 100
                return default
        
        controller = LDWController(DisabledConfig())
        
        state = vehicle_state_factory(
            speed_kmph=100,
            lane_offset_m=0.8,
            object_distance_m=100
        )
        
        result = controller.evaluate(state)
        
        assert not result.is_active
        assert "disabled" in result.reason.lower()


class TestLDWWithScenarios:
    """Tests using generated scenarios."""
    
    @pytest.mark.functional
    @pytest.mark.ldw
    def test_ldw_normal_scenarios(
        self,
        ldw_controller: LDWController,
        normal_scenarios: List[Scenario],
        scenario_to_vehicle_state
    ):
        """Test LDW with normal driving scenarios."""
        # Test first 10 normal scenarios
        for scenario in normal_scenarios[:10]:
            state = scenario_to_vehicle_state(scenario)
            result = ldw_controller.evaluate(state)
            
            assert result.is_active == scenario.expected_ldw, (
                f"Scenario {scenario.scenario_id}: "
                f"Expected LDW={scenario.expected_ldw}, got {result.is_active}. "
                f"Reason: {result.reason}"
            )
    
    @pytest.mark.functional
    @pytest.mark.ldw
    def test_ldw_trigger_scenarios(
        self,
        ldw_controller: LDWController,
        ldw_trigger_scenarios: List[Scenario],
        scenario_to_vehicle_state
    ):
        """Test LDW with trigger scenarios."""
        for scenario in ldw_trigger_scenarios[:10]:
            state = scenario_to_vehicle_state(scenario)
            result = ldw_controller.evaluate(state)
            
            assert result.is_active == scenario.expected_ldw, (
                f"Scenario {scenario.scenario_id}: "
                f"Expected LDW={scenario.expected_ldw}, got {result.is_active}. "
                f"Reason: {result.reason}"
            )


class TestLDWTiming:
    """Tests for LDW timing constraints."""
    
    @pytest.mark.timing
    @pytest.mark.ldw
    def test_ldw_decision_timing(
        self,
        ldw_controller: LDWController,
        config,
        vehicle_state_factory
    ):
        """LDW decision should be made within activation delay."""
        max_delay = config.get("features.ldw.activation_delay_ms")
        
        state = vehicle_state_factory(
            speed_kmph=100,
            lane_offset_m=0.7,
            object_distance_m=100
        )
        
        result, timing_ok = ldw_controller.evaluate_with_timing(state)
        
        assert timing_ok, (
            f"LDW decision took {result.decision_time_ms:.2f}ms, "
            f"exceeds max {max_delay}ms"
        )
    
    @pytest.mark.timing
    @pytest.mark.ldw
    def test_ldw_decision_time_recorded(
        self,
        ldw_controller: LDWController,
        vehicle_state_factory
    ):
        """LDW should record decision time."""
        state = vehicle_state_factory(speed_kmph=80, lane_offset_m=0.6)
        
        result = ldw_controller.evaluate(state)
        
        assert result.decision_time_ms >= 0
        assert result.decision_time_ms < 100  # Sanity check
