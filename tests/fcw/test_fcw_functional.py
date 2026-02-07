"""
FCW Functional Tests

Tests for Forward Collision Warning functionality.
Validates FCW activation under various scenarios.

Author: ADAS Testing Framework
"""

import pytest
from typing import List

from src.simulation.vehicle_state import VehicleState
from src.adas_logic.fcw_controller import FCWController, FCWResult
from src.utils.dataset_generator import Scenario


class TestFCWSafeDistance:
    """Tests for FCW safe distance behavior."""
    
    @pytest.mark.functional
    @pytest.mark.fcw
    def test_fcw_inactive_safe_distance(
        self,
        fcw_controller: FCWController,
        vehicle_state_factory
    ):
        """FCW should not trigger when at safe distance."""
        state = vehicle_state_factory(
            speed_kmph=80,
            lane_offset_m=0,
            object_distance_m=100  # Well beyond safe distance
        )
        
        result = fcw_controller.evaluate(state)
        
        assert not result.is_active, f"FCW should not trigger: {result.reason}"
        assert "Safe distance" in result.reason
    
    @pytest.mark.functional
    @pytest.mark.fcw
    def test_fcw_active_close_object(
        self,
        fcw_controller: FCWController,
        config,
        vehicle_state_factory
    ):
        """FCW should trigger when object is too close."""
        safe_distance = config.get("features.fcw.safe_distance_m")
        
        state = vehicle_state_factory(
            speed_kmph=80,
            lane_offset_m=0,
            object_distance_m=safe_distance - 10  # Below threshold
        )
        
        result = fcw_controller.evaluate(state)
        
        assert result.is_active, f"FCW should trigger: {result.reason}"
        assert "Collision warning" in result.reason
    
    @pytest.mark.functional
    @pytest.mark.fcw
    @pytest.mark.parametrize("distance", [10, 20, 30, 40, 49])
    def test_fcw_active_various_close_distances(
        self,
        fcw_controller: FCWController,
        vehicle_state_factory,
        distance: float
    ):
        """FCW should trigger for various close distances."""
        state = vehicle_state_factory(
            speed_kmph=80,
            lane_offset_m=0,
            object_distance_m=distance
        )
        
        result = fcw_controller.evaluate(state)
        
        assert result.is_active, f"FCW should trigger at {distance}m"
        assert result.distance_m == distance
    
    @pytest.mark.functional
    @pytest.mark.fcw
    @pytest.mark.parametrize("distance", [60, 80, 100, 150])
    def test_fcw_inactive_safe_distances(
        self,
        fcw_controller: FCWController,
        vehicle_state_factory,
        distance: float
    ):
        """FCW should not trigger for safe distances."""
        state = vehicle_state_factory(
            speed_kmph=80,
            lane_offset_m=0,
            object_distance_m=distance
        )
        
        result = fcw_controller.evaluate(state)
        
        assert not result.is_active, f"FCW should not trigger at {distance}m"


class TestFCWSpeedRequirements:
    """Tests for FCW speed requirements."""
    
    @pytest.mark.functional
    @pytest.mark.fcw
    def test_fcw_inactive_below_min_speed(
        self,
        fcw_controller: FCWController,
        config,
        vehicle_state_factory
    ):
        """FCW should not trigger below minimum speed."""
        min_speed = config.get("features.fcw.min_speed_kmph")
        
        state = vehicle_state_factory(
            speed_kmph=min_speed - 5,  # Below minimum
            lane_offset_m=0,
            object_distance_m=20  # Very close
        )
        
        result = fcw_controller.evaluate(state)
        
        assert not result.is_active, f"FCW should not trigger: {result.reason}"
        assert "Speed too low" in result.reason
    
    @pytest.mark.functional
    @pytest.mark.fcw
    def test_fcw_active_at_min_speed(
        self,
        fcw_controller: FCWController,
        config,
        vehicle_state_factory
    ):
        """FCW should trigger at minimum speed with close object."""
        min_speed = config.get("features.fcw.min_speed_kmph")
        
        state = vehicle_state_factory(
            speed_kmph=min_speed,  # At minimum
            lane_offset_m=0,
            object_distance_m=30  # Close
        )
        
        result = fcw_controller.evaluate(state)
        
        assert result.is_active, f"FCW should trigger at min speed: {result.reason}"
    
    @pytest.mark.functional
    @pytest.mark.fcw
    @pytest.mark.parametrize("speed", [0, 5, 10, 20, 29])
    def test_fcw_inactive_low_speeds(
        self,
        fcw_controller: FCWController,
        vehicle_state_factory,
        speed: float
    ):
        """FCW should never trigger at low speeds."""
        state = vehicle_state_factory(
            speed_kmph=speed,
            lane_offset_m=0,
            object_distance_m=10  # Very close
        )
        
        result = fcw_controller.evaluate(state)
        
        assert not result.is_active, f"FCW should not trigger at {speed} km/h"


class TestFCWNoObject:
    """Tests for FCW when no object detected."""
    
    @pytest.mark.functional
    @pytest.mark.fcw
    def test_fcw_inactive_no_object(
        self,
        fcw_controller: FCWController,
        vehicle_state_factory
    ):
        """FCW should not trigger when no object detected."""
        state = vehicle_state_factory(
            speed_kmph=100,
            lane_offset_m=0,
            object_distance_m=None  # No object
        )
        
        result = fcw_controller.evaluate(state)
        
        assert not result.is_active, f"FCW should not trigger: {result.reason}"
        assert "No object" in result.reason
    
    @pytest.mark.functional
    @pytest.mark.fcw
    def test_fcw_handles_none_distance(self, fcw_controller: FCWController):
        """FCW should handle None distance gracefully."""
        state = VehicleState(
            speed_kmph=100,
            lane_offset_m=0,
            object_distance_m=None
        )
        
        result = fcw_controller.evaluate(state)
        
        assert not result.is_active
        assert result.distance_m is None


class TestFCWFeatureControl:
    """Tests for FCW feature enable/disable."""
    
    @pytest.mark.functional
    @pytest.mark.fcw
    def test_fcw_disabled_no_trigger(self, vehicle_state_factory):
        """FCW should not trigger when feature is disabled."""
        # Create a simple wrapper that mimics ConfigLoader behavior
        class DisabledConfig:
            def get(self, key, default=None):
                if key == "features.fcw.enabled":
                    return False
                if key == "features.fcw.min_speed_kmph":
                    return 30
                if key == "features.fcw.safe_distance_m":
                    return 50
                if key == "features.fcw.reaction_time_ms":
                    return 200
                return default
        
        controller = FCWController(DisabledConfig())
        
        state = vehicle_state_factory(
            speed_kmph=100,
            lane_offset_m=0,
            object_distance_m=10  # Very close
        )
        
        result = controller.evaluate(state)
        
        assert not result.is_active
        assert "disabled" in result.reason.lower()


class TestFCWWithScenarios:
    """Tests using generated scenarios."""
    
    @pytest.mark.functional
    @pytest.mark.fcw
    def test_fcw_normal_scenarios(
        self,
        fcw_controller: FCWController,
        normal_scenarios: List[Scenario],
        scenario_to_vehicle_state
    ):
        """Test FCW with normal driving scenarios."""
        for scenario in normal_scenarios[:10]:
            state = scenario_to_vehicle_state(scenario)
            result = fcw_controller.evaluate(state)
            
            assert result.is_active == scenario.expected_fcw, (
                f"Scenario {scenario.scenario_id}: "
                f"Expected FCW={scenario.expected_fcw}, got {result.is_active}. "
                f"Reason: {result.reason}"
            )
    
    @pytest.mark.functional
    @pytest.mark.fcw
    def test_fcw_trigger_scenarios(
        self,
        fcw_controller: FCWController,
        fcw_trigger_scenarios: List[Scenario],
        scenario_to_vehicle_state
    ):
        """Test FCW with trigger scenarios."""
        for scenario in fcw_trigger_scenarios[:10]:
            state = scenario_to_vehicle_state(scenario)
            result = fcw_controller.evaluate(state)
            
            assert result.is_active == scenario.expected_fcw, (
                f"Scenario {scenario.scenario_id}: "
                f"Expected FCW={scenario.expected_fcw}, got {result.is_active}. "
                f"Reason: {result.reason}"
            )


class TestFCWTimeToCollision:
    """Tests for FCW Time To Collision calculation."""
    
    @pytest.mark.functional
    @pytest.mark.fcw
    def test_fcw_ttc_calculation(
        self,
        fcw_controller: FCWController,
        vehicle_state_factory
    ):
        """FCW should correctly calculate TTC."""
        # 72 km/h = 20 m/s, 100m distance = 5 seconds TTC
        state = vehicle_state_factory(
            speed_kmph=72,
            lane_offset_m=0,
            object_distance_m=100
        )
        
        ttc = fcw_controller.calculate_ttc(state)
        
        assert ttc == pytest.approx(5.0, abs=0.1)
    
    @pytest.mark.functional
    @pytest.mark.fcw
    def test_fcw_ttc_no_object(
        self,
        fcw_controller: FCWController,
        vehicle_state_factory
    ):
        """FCW TTC should be None when no object."""
        state = vehicle_state_factory(
            speed_kmph=100,
            lane_offset_m=0,
            object_distance_m=None
        )
        
        ttc = fcw_controller.calculate_ttc(state)
        
        assert ttc is None
    
    @pytest.mark.functional
    @pytest.mark.fcw
    def test_fcw_ttc_stationary(
        self,
        fcw_controller: FCWController,
        vehicle_state_factory
    ):
        """FCW TTC should be None when vehicle stationary."""
        state = vehicle_state_factory(
            speed_kmph=0,
            lane_offset_m=0,
            object_distance_m=50
        )
        
        ttc = fcw_controller.calculate_ttc(state)
        
        assert ttc is None


class TestFCWTiming:
    """Tests for FCW timing constraints."""
    
    @pytest.mark.timing
    @pytest.mark.fcw
    def test_fcw_decision_timing(
        self,
        fcw_controller: FCWController,
        config,
        vehicle_state_factory
    ):
        """FCW decision should be made within reaction time."""
        max_reaction = config.get("features.fcw.reaction_time_ms")
        
        state = vehicle_state_factory(
            speed_kmph=100,
            lane_offset_m=0,
            object_distance_m=30
        )
        
        result, timing_ok = fcw_controller.evaluate_with_timing(state)
        
        assert timing_ok, (
            f"FCW decision took {result.decision_time_ms:.2f}ms, "
            f"exceeds max {max_reaction}ms"
        )
    
    @pytest.mark.timing
    @pytest.mark.fcw
    def test_fcw_decision_time_recorded(
        self,
        fcw_controller: FCWController,
        vehicle_state_factory
    ):
        """FCW should record decision time."""
        state = vehicle_state_factory(
            speed_kmph=80,
            lane_offset_m=0,
            object_distance_m=40
        )
        
        result = fcw_controller.evaluate(state)
        
        assert result.decision_time_ms >= 0
        assert result.decision_time_ms < 100  # Sanity check
