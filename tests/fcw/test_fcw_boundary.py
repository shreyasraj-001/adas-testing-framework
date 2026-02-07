"""
FCW Boundary Tests

Tests for Forward Collision Warning boundary conditions.
Validates FCW behavior at exact threshold values.

Author: ADAS Testing Framework
"""

import pytest

from src.simulation.vehicle_state import VehicleState
from src.adas_logic.fcw_controller import FCWController


class TestFCWBoundaryDistance:
    """Tests for FCW distance threshold boundaries."""
    
    @pytest.mark.boundary
    @pytest.mark.fcw
    def test_fcw_exactly_at_safe_distance_inactive(
        self,
        fcw_controller: FCWController,
        config,
        vehicle_state_factory
    ):
        """FCW should NOT trigger at exactly safe distance (boundary is exclusive)."""
        safe_distance = config.get("features.fcw.safe_distance_m")
        
        state = vehicle_state_factory(
            speed_kmph=80,
            lane_offset_m=0,
            object_distance_m=safe_distance  # Exactly at boundary
        )
        
        result = fcw_controller.evaluate(state)
        
        assert not result.is_active, (
            f"FCW should not trigger at exactly {safe_distance}m"
        )
    
    @pytest.mark.boundary
    @pytest.mark.fcw
    def test_fcw_just_below_safe_distance_active(
        self,
        fcw_controller: FCWController,
        config,
        vehicle_state_factory
    ):
        """FCW should trigger just below safe distance."""
        safe_distance = config.get("features.fcw.safe_distance_m")
        
        state = vehicle_state_factory(
            speed_kmph=80,
            lane_offset_m=0,
            object_distance_m=safe_distance - 0.1  # Just below
        )
        
        result = fcw_controller.evaluate(state)
        
        assert result.is_active, (
            f"FCW should trigger just below {safe_distance}m: {result.reason}"
        )
    
    @pytest.mark.boundary
    @pytest.mark.fcw
    def test_fcw_just_above_safe_distance_inactive(
        self,
        fcw_controller: FCWController,
        config,
        vehicle_state_factory
    ):
        """FCW should NOT trigger just above safe distance."""
        safe_distance = config.get("features.fcw.safe_distance_m")
        
        state = vehicle_state_factory(
            speed_kmph=80,
            lane_offset_m=0,
            object_distance_m=safe_distance + 0.1  # Just above
        )
        
        result = fcw_controller.evaluate(state)
        
        assert not result.is_active, (
            f"FCW should not trigger at {safe_distance + 0.1}m"
        )


class TestFCWBoundarySpeed:
    """Tests for FCW speed threshold boundaries."""
    
    @pytest.mark.boundary
    @pytest.mark.fcw
    def test_fcw_exactly_at_min_speed_active(
        self,
        fcw_controller: FCWController,
        config,
        vehicle_state_factory
    ):
        """FCW should trigger at exactly minimum speed with close object."""
        min_speed = config.get("features.fcw.min_speed_kmph")
        
        state = vehicle_state_factory(
            speed_kmph=min_speed,  # Exactly at minimum
            lane_offset_m=0,
            object_distance_m=30  # Close object
        )
        
        result = fcw_controller.evaluate(state)
        
        assert result.is_active, (
            f"FCW should trigger at exactly {min_speed}km/h with close object"
        )
    
    @pytest.mark.boundary
    @pytest.mark.fcw
    def test_fcw_just_below_min_speed_inactive(
        self,
        fcw_controller: FCWController,
        config,
        vehicle_state_factory
    ):
        """FCW should NOT trigger just below minimum speed."""
        min_speed = config.get("features.fcw.min_speed_kmph")
        
        state = vehicle_state_factory(
            speed_kmph=min_speed - 0.1,  # Just below
            lane_offset_m=0,
            object_distance_m=20  # Very close
        )
        
        result = fcw_controller.evaluate(state)
        
        assert not result.is_active, (
            f"FCW should not trigger at {min_speed - 0.1}km/h"
        )
    
    @pytest.mark.boundary
    @pytest.mark.fcw
    def test_fcw_just_above_min_speed_active(
        self,
        fcw_controller: FCWController,
        config,
        vehicle_state_factory
    ):
        """FCW should trigger just above minimum speed with close object."""
        min_speed = config.get("features.fcw.min_speed_kmph")
        
        state = vehicle_state_factory(
            speed_kmph=min_speed + 0.1,  # Just above
            lane_offset_m=0,
            object_distance_m=30  # Close object
        )
        
        result = fcw_controller.evaluate(state)
        
        assert result.is_active, (
            f"FCW should trigger just above {min_speed}km/h with close object"
        )


class TestFCWBoundaryZeroValues:
    """Tests for FCW behavior with zero and edge values."""
    
    @pytest.mark.boundary
    @pytest.mark.fcw
    def test_fcw_zero_speed_inactive(
        self,
        fcw_controller: FCWController,
        vehicle_state_factory
    ):
        """FCW should not trigger when vehicle is stationary."""
        state = vehicle_state_factory(
            speed_kmph=0,
            lane_offset_m=0,
            object_distance_m=10  # Very close
        )
        
        result = fcw_controller.evaluate(state)
        
        assert not result.is_active, "FCW should not trigger when stationary"
    
    @pytest.mark.boundary
    @pytest.mark.fcw
    def test_fcw_zero_distance_active(
        self,
        fcw_controller: FCWController,
        vehicle_state_factory
    ):
        """FCW should trigger at zero/near-zero distance."""
        state = vehicle_state_factory(
            speed_kmph=50,
            lane_offset_m=0,
            object_distance_m=1  # Almost touching
        )
        
        result = fcw_controller.evaluate(state)
        
        assert result.is_active, "FCW should trigger at very close distance"
    
    @pytest.mark.boundary
    @pytest.mark.fcw
    def test_fcw_minimum_valid_distance(
        self,
        fcw_controller: FCWController,
        vehicle_state_factory
    ):
        """FCW should handle minimum valid distance."""
        state = vehicle_state_factory(
            speed_kmph=60,
            lane_offset_m=0,
            object_distance_m=0.1  # Minimum realistic distance
        )
        
        result = fcw_controller.evaluate(state)
        
        assert result.is_active
        assert result.distance_m == 0.1


class TestFCWBoundaryScenarios:
    """Tests using boundary scenarios from generated data."""
    
    @pytest.mark.boundary
    @pytest.mark.fcw
    def test_fcw_boundary_scenarios(
        self,
        fcw_controller: FCWController,
        boundary_scenarios,
        scenario_to_vehicle_state
    ):
        """Test FCW with boundary scenarios."""
        for scenario in boundary_scenarios:
            state = scenario_to_vehicle_state(scenario)
            result = fcw_controller.evaluate(state)
            
            # Verify result matches expected
            assert result.is_active == scenario.expected_fcw, (
                f"Boundary scenario {scenario.scenario_id}: "
                f"Expected FCW={scenario.expected_fcw}, got {result.is_active}. "
                f"Speed={scenario.speed_kmph}, Distance={scenario.object_distance_m}. "
                f"Reason: {result.reason}"
            )


class TestFCWCriticalLevel:
    """Tests for FCW critical warning level."""
    
    @pytest.mark.boundary
    @pytest.mark.fcw
    def test_fcw_critical_at_very_close_distance(
        self,
        fcw_controller: FCWController,
        vehicle_state_factory
    ):
        """FCW should indicate critical level for very close objects."""
        state = vehicle_state_factory(
            speed_kmph=80,
            lane_offset_m=0,
            object_distance_m=20  # Well below 30m critical threshold
        )
        
        result = fcw_controller.evaluate(state)
        
        assert result.is_active
        assert result.distance_m is not None
        assert result.distance_m < 30
    
    @pytest.mark.boundary
    @pytest.mark.fcw
    def test_fcw_warning_at_moderate_distance(
        self,
        fcw_controller: FCWController,
        config,
        vehicle_state_factory
    ):
        """FCW should give standard warning at moderate distance."""
        safe_distance = config.get("features.fcw.safe_distance_m")
        
        state = vehicle_state_factory(
            speed_kmph=80,
            lane_offset_m=0,
            object_distance_m=safe_distance - 10  # Just inside threshold
        )
        
        result = fcw_controller.evaluate(state)
        
        assert result.is_active
        assert result.distance_m > 30  # Above critical threshold
