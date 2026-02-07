"""
LDW Boundary Tests

Tests for Lane Departure Warning boundary conditions.
Validates LDW behavior at exact threshold values.

Author: ADAS Testing Framework
"""

import pytest

from src.simulation.vehicle_state import VehicleState
from src.adas_logic.ldw_controller import LDWController


class TestLDWBoundaryOffset:
    """Tests for LDW offset threshold boundaries."""
    
    @pytest.mark.boundary
    @pytest.mark.ldw
    def test_ldw_exactly_at_threshold_inactive(
        self,
        ldw_controller: LDWController,
        config,
        vehicle_state_factory
    ):
        """LDW should NOT trigger at exactly threshold value (boundary is exclusive)."""
        threshold = config.get("features.ldw.lane_offset_threshold_m")
        
        state = vehicle_state_factory(
            speed_kmph=80,
            lane_offset_m=threshold,  # Exactly at boundary
            object_distance_m=100
        )
        
        result = ldw_controller.evaluate(state)
        
        assert not result.is_active, (
            f"LDW should not trigger at exactly {threshold}m offset"
        )
    
    @pytest.mark.boundary
    @pytest.mark.ldw
    def test_ldw_just_above_threshold_active(
        self,
        ldw_controller: LDWController,
        config,
        vehicle_state_factory
    ):
        """LDW should trigger just above threshold."""
        threshold = config.get("features.ldw.lane_offset_threshold_m")
        
        state = vehicle_state_factory(
            speed_kmph=80,
            lane_offset_m=threshold + 0.01,  # Just above
            object_distance_m=100
        )
        
        result = ldw_controller.evaluate(state)
        
        assert result.is_active, (
            f"LDW should trigger just above {threshold}m: {result.reason}"
        )
    
    @pytest.mark.boundary
    @pytest.mark.ldw
    def test_ldw_just_below_threshold_inactive(
        self,
        ldw_controller: LDWController,
        config,
        vehicle_state_factory
    ):
        """LDW should NOT trigger just below threshold."""
        threshold = config.get("features.ldw.lane_offset_threshold_m")
        
        state = vehicle_state_factory(
            speed_kmph=80,
            lane_offset_m=threshold - 0.01,  # Just below
            object_distance_m=100
        )
        
        result = ldw_controller.evaluate(state)
        
        assert not result.is_active, (
            f"LDW should not trigger at {threshold - 0.01}m offset"
        )
    
    @pytest.mark.boundary
    @pytest.mark.ldw
    def test_ldw_negative_threshold_symmetric(
        self,
        ldw_controller: LDWController,
        config,
        vehicle_state_factory
    ):
        """LDW threshold should work symmetrically for negative offsets."""
        threshold = config.get("features.ldw.lane_offset_threshold_m")
        
        # Just below negative threshold (should trigger)
        state_trigger = vehicle_state_factory(
            speed_kmph=80,
            lane_offset_m=-(threshold + 0.01),
            object_distance_m=100
        )
        
        # At negative threshold (should not trigger)
        state_no_trigger = vehicle_state_factory(
            speed_kmph=80,
            lane_offset_m=-threshold,
            object_distance_m=100
        )
        
        result_trigger = ldw_controller.evaluate(state_trigger)
        result_no_trigger = ldw_controller.evaluate(state_no_trigger)
        
        assert result_trigger.is_active, "Should trigger for negative offset beyond threshold"
        assert not result_no_trigger.is_active, "Should not trigger at negative threshold"


class TestLDWBoundarySpeed:
    """Tests for LDW speed threshold boundaries."""
    
    @pytest.mark.boundary
    @pytest.mark.ldw
    def test_ldw_exactly_at_min_speed_active(
        self,
        ldw_controller: LDWController,
        config,
        vehicle_state_factory
    ):
        """LDW should trigger at exactly minimum speed with departure."""
        min_speed = config.get("features.ldw.min_speed_kmph")
        
        state = vehicle_state_factory(
            speed_kmph=min_speed,  # Exactly at minimum
            lane_offset_m=0.7,  # Trigger condition
            object_distance_m=100
        )
        
        result = ldw_controller.evaluate(state)
        
        assert result.is_active, (
            f"LDW should trigger at exactly {min_speed}km/h with offset"
        )
    
    @pytest.mark.boundary
    @pytest.mark.ldw
    def test_ldw_just_below_min_speed_inactive(
        self,
        ldw_controller: LDWController,
        config,
        vehicle_state_factory
    ):
        """LDW should NOT trigger just below minimum speed."""
        min_speed = config.get("features.ldw.min_speed_kmph")
        
        state = vehicle_state_factory(
            speed_kmph=min_speed - 0.1,  # Just below
            lane_offset_m=0.9,  # Large offset
            object_distance_m=100
        )
        
        result = ldw_controller.evaluate(state)
        
        assert not result.is_active, (
            f"LDW should not trigger at {min_speed - 0.1}km/h"
        )
    
    @pytest.mark.boundary
    @pytest.mark.ldw
    def test_ldw_just_above_min_speed_active(
        self,
        ldw_controller: LDWController,
        config,
        vehicle_state_factory
    ):
        """LDW should trigger just above minimum speed with departure."""
        min_speed = config.get("features.ldw.min_speed_kmph")
        
        state = vehicle_state_factory(
            speed_kmph=min_speed + 0.1,  # Just above
            lane_offset_m=0.7,  # Trigger condition
            object_distance_m=100
        )
        
        result = ldw_controller.evaluate(state)
        
        assert result.is_active, (
            f"LDW should trigger just above {min_speed}km/h with offset"
        )


class TestLDWBoundaryZeroValues:
    """Tests for LDW behavior with zero values."""
    
    @pytest.mark.boundary
    @pytest.mark.ldw
    def test_ldw_zero_speed_inactive(
        self,
        ldw_controller: LDWController,
        vehicle_state_factory
    ):
        """LDW should not trigger when vehicle is stationary."""
        state = vehicle_state_factory(
            speed_kmph=0,
            lane_offset_m=1.0,  # Large offset
            object_distance_m=100
        )
        
        result = ldw_controller.evaluate(state)
        
        assert not result.is_active, "LDW should not trigger when stationary"
    
    @pytest.mark.boundary
    @pytest.mark.ldw
    def test_ldw_zero_offset_inactive(
        self,
        ldw_controller: LDWController,
        vehicle_state_factory
    ):
        """LDW should not trigger with zero offset (perfectly centered)."""
        state = vehicle_state_factory(
            speed_kmph=100,
            lane_offset_m=0,  # Perfectly centered
            object_distance_m=100
        )
        
        result = ldw_controller.evaluate(state)
        
        assert not result.is_active, "LDW should not trigger when centered"
        assert result.direction is None


class TestLDWBoundaryScenarios:
    """Tests using boundary scenarios from generated data."""
    
    @pytest.mark.boundary
    @pytest.mark.ldw
    def test_ldw_boundary_scenarios(
        self,
        ldw_controller: LDWController,
        boundary_scenarios,
        scenario_to_vehicle_state
    ):
        """Test LDW with boundary scenarios."""
        for scenario in boundary_scenarios:
            state = scenario_to_vehicle_state(scenario)
            result = ldw_controller.evaluate(state)
            
            # Verify result matches expected
            assert result.is_active == scenario.expected_ldw, (
                f"Boundary scenario {scenario.scenario_id}: "
                f"Expected LDW={scenario.expected_ldw}, got {result.is_active}. "
                f"Speed={scenario.speed_kmph}, Offset={scenario.lane_offset_m}. "
                f"Reason: {result.reason}"
            )
