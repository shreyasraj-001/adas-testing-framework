"""
Integration Tests

End-to-end integration tests for the complete ADAS testing pipeline.
Tests the full flow from scenario generation through CAN communication.

Author: ADAS Testing Framework
"""

import pytest
import time
from typing import List

from src.utils.config_loader import ConfigLoader
from src.utils.dataset_generator import DatasetGenerator, Scenario
from src.simulation.vehicle_state import VehicleState
from src.simulation.sensor_simulator import SensorFusion, DeterministicSensorFusion
from src.adas_logic.ldw_controller import LDWController
from src.adas_logic.fcw_controller import FCWController
from src.communication.can_simulator import CANBus, CANEncoder, CANDecoder


class TestEndToEndIntegration:
    """End-to-end integration tests."""
    
    @pytest.mark.integration
    def test_complete_adas_pipeline(
        self,
        config: ConfigLoader,
        deterministic_fusion: DeterministicSensorFusion,
        ldw_controller: LDWController,
        fcw_controller: FCWController,
        can_bus: CANBus
    ):
        """
        Test complete ADAS evaluation pipeline.
        
        Flow: Scenario → Sensors → ADAS Logic → CAN → Decode → Validate
        """
        # Create test scenario
        scenario = {
            "scenario_id": "INT001",
            "speed_kmph": 80,
            "lane_offset_m": 0.7,  # Should trigger LDW
            "object_distance_m": 100  # Should not trigger FCW
        }
        
        # Step 1: Sensor Simulation
        vehicle_state, sensor_output = deterministic_fusion.get_vehicle_state(scenario)
        
        assert vehicle_state.speed_kmph == scenario["speed_kmph"]
        assert vehicle_state.lane_offset_m == scenario["lane_offset_m"]
        
        # Step 2: ADAS Logic Evaluation
        ldw_result = ldw_controller.evaluate(vehicle_state)
        fcw_result = fcw_controller.evaluate(vehicle_state)
        
        assert ldw_result.is_active, "LDW should be active"
        assert not fcw_result.is_active, "FCW should not be active"
        
        # Step 3: CAN Encoding
        can_message = CANEncoder.encode_adas_status(
            ldw_active=ldw_result.is_active,
            fcw_active=fcw_result.is_active,
            ldw_direction=ldw_result.direction,
            object_distance_m=vehicle_state.object_distance_m,
            speed_kmph=vehicle_state.speed_kmph,
            lane_offset_m=vehicle_state.lane_offset_m
        )
        
        assert can_message.can_id == 0x200
        assert len(can_message.data) == 8
        
        # Step 4: CAN Bus Transmission
        success = can_bus.send(can_message)
        assert success, "CAN message should be sent successfully"
        
        # Step 5: CAN Reception and Decoding
        received = can_bus.receive(0x200)
        assert received is not None, "Should receive CAN message"
        
        decoded = CANDecoder.decode_adas_status(received)
        
        # Step 6: Validation
        assert decoded["ldw_active"] == ldw_result.is_active
        assert decoded["fcw_active"] == fcw_result.is_active
        assert decoded["ldw_direction"] == ldw_result.direction
    
    @pytest.mark.integration
    def test_fcw_trigger_pipeline(
        self,
        deterministic_fusion: DeterministicSensorFusion,
        ldw_controller: LDWController,
        fcw_controller: FCWController,
        can_bus: CANBus
    ):
        """Test pipeline with FCW trigger scenario."""
        scenario = {
            "scenario_id": "INT002",
            "speed_kmph": 70,
            "lane_offset_m": 0.1,  # Should not trigger LDW
            "object_distance_m": 35  # Should trigger FCW
        }
        
        vehicle_state, _ = deterministic_fusion.get_vehicle_state(scenario)
        
        ldw_result = ldw_controller.evaluate(vehicle_state)
        fcw_result = fcw_controller.evaluate(vehicle_state)
        
        assert not ldw_result.is_active, "LDW should not trigger"
        assert fcw_result.is_active, "FCW should trigger"
        
        # Encode and send
        can_message = CANEncoder.encode_adas_status(
            ldw_active=ldw_result.is_active,
            fcw_active=fcw_result.is_active,
            object_distance_m=vehicle_state.object_distance_m,
            speed_kmph=vehicle_state.speed_kmph,
            lane_offset_m=vehicle_state.lane_offset_m
        )
        can_bus.send(can_message)
        
        # Receive and decode
        received = can_bus.receive(0x200)
        decoded = CANDecoder.decode_adas_status(received)
        
        assert decoded["fcw_active"]
        assert not decoded["ldw_active"]
    
    @pytest.mark.integration
    def test_simultaneous_triggers_pipeline(
        self,
        deterministic_fusion: DeterministicSensorFusion,
        ldw_controller: LDWController,
        fcw_controller: FCWController,
        can_bus: CANBus
    ):
        """Test pipeline with both LDW and FCW triggers."""
        scenario = {
            "scenario_id": "INT003",
            "speed_kmph": 80,
            "lane_offset_m": 0.7,  # Should trigger LDW
            "object_distance_m": 40  # Should trigger FCW
        }
        
        vehicle_state, _ = deterministic_fusion.get_vehicle_state(scenario)
        
        ldw_result = ldw_controller.evaluate(vehicle_state)
        fcw_result = fcw_controller.evaluate(vehicle_state)
        
        assert ldw_result.is_active, "LDW should trigger"
        assert fcw_result.is_active, "FCW should trigger"
        
        # Encode and send
        can_message = CANEncoder.encode_adas_status(
            ldw_active=ldw_result.is_active,
            fcw_active=fcw_result.is_active,
            ldw_direction=ldw_result.direction,
            object_distance_m=vehicle_state.object_distance_m,
            speed_kmph=vehicle_state.speed_kmph,
            lane_offset_m=vehicle_state.lane_offset_m
        )
        can_bus.send(can_message)
        
        # Receive and decode
        received = can_bus.receive(0x200)
        decoded = CANDecoder.decode_adas_status(received)
        
        assert decoded["ldw_active"]
        assert decoded["fcw_active"]
    
    @pytest.mark.integration
    def test_generated_scenarios_pipeline(
        self,
        config: ConfigLoader,
        all_scenarios: List[Scenario],
        deterministic_fusion: DeterministicSensorFusion,
        ldw_controller: LDWController,
        fcw_controller: FCWController
    ):
        """Test pipeline with generated scenarios."""
        passed = 0
        failed = 0
        
        for scenario in all_scenarios[:20]:  # Test first 20 scenarios
            scenario_dict = {
                "scenario_id": scenario.scenario_id,
                "speed_kmph": scenario.speed_kmph,
                "lane_offset_m": scenario.lane_offset_m,
                "object_distance_m": scenario.object_distance_m
            }
            
            vehicle_state, _ = deterministic_fusion.get_vehicle_state(scenario_dict)
            
            ldw_result = ldw_controller.evaluate(vehicle_state)
            fcw_result = fcw_controller.evaluate(vehicle_state)
            
            ldw_match = ldw_result.is_active == scenario.expected_ldw
            fcw_match = fcw_result.is_active == scenario.expected_fcw
            
            if ldw_match and fcw_match:
                passed += 1
            else:
                failed += 1
        
        assert failed == 0, f"Failed {failed} out of {passed + failed} scenarios"


class TestDataGeneratorIntegration:
    """Tests for data generator integration."""
    
    @pytest.mark.integration
    def test_generate_and_load_scenarios(self, config: ConfigLoader, tmp_path):
        """Test scenario generation and loading cycle."""
        generator = DatasetGenerator(config)
        scenarios = generator.generate(num_scenarios=50)
        
        assert len(scenarios) == 50
        
        # Export and reload
        csv_path = tmp_path / "test_scenarios.csv"
        generator.export_csv(str(csv_path))
        
        # Create new generator and load
        new_generator = DatasetGenerator(config)
        loaded = new_generator.load_scenarios(str(csv_path))
        
        assert len(loaded) == 50
        
        # Verify first scenario matches
        assert loaded[0].scenario_id == scenarios[0].scenario_id
        assert loaded[0].speed_kmph == scenarios[0].speed_kmph
    
    @pytest.mark.integration
    def test_scenario_category_distribution(self, config: ConfigLoader):
        """Test scenario category distribution."""
        generator = DatasetGenerator(config)
        scenarios = generator.generate(num_scenarios=100)
        
        # Count categories
        categories = {}
        for s in scenarios:
            categories[s.category] = categories.get(s.category, 0) + 1
        
        # Verify distribution (with some tolerance)
        assert categories.get("normal", 0) >= 55  # ~60%
        assert categories.get("ldw_trigger", 0) >= 12  # ~15%
        assert categories.get("fcw_trigger", 0) >= 12  # ~15%


class TestCANIntegration:
    """Tests for CAN communication integration."""
    
    @pytest.mark.integration
    def test_can_roundtrip(self, can_bus: CANBus):
        """Test CAN message encoding, sending, receiving, and decoding."""
        # Encode
        original = CANEncoder.encode_adas_status(
            ldw_active=True,
            fcw_active=False,
            ldw_direction="left",
            object_distance_m=75.5,
            speed_kmph=95.3,
            lane_offset_m=-0.65
        )
        
        # Send
        can_bus.send(original)
        
        # Receive
        received = can_bus.receive(0x200)
        assert received is not None
        
        # Decode
        decoded = CANDecoder.decode_adas_status(received)
        
        # Validate
        assert decoded["ldw_active"] == True
        assert decoded["fcw_active"] == False
        assert decoded["ldw_direction"] == "left"
        assert decoded["object_distance_m"] == pytest.approx(75.5, abs=0.1)
        assert decoded["speed_kmph"] == pytest.approx(95.3, abs=0.1)
        assert decoded["lane_offset_m"] == pytest.approx(-0.65, abs=0.02)
    
    @pytest.mark.integration
    def test_can_stats(self, can_bus: CANBus):
        """Test CAN bus statistics tracking."""
        can_bus.reset_stats()
        
        for i in range(5):
            msg = CANEncoder.encode_adas_status(
                ldw_active=i % 2 == 0,
                fcw_active=i % 2 == 1
            )
            can_bus.send(msg)
        
        stats = can_bus.get_stats()
        assert stats["tx_count"] == 5
        assert stats["lost_count"] == 0
        assert stats["error_count"] == 0


class TestTimingIntegration:
    """Tests for timing constraints across the pipeline."""
    
    @pytest.mark.timing
    @pytest.mark.integration
    def test_end_to_end_latency(
        self,
        deterministic_fusion: DeterministicSensorFusion,
        ldw_controller: LDWController,
        fcw_controller: FCWController,
        can_bus: CANBus
    ):
        """Measure end-to-end processing latency."""
        scenario = {
            "scenario_id": "TIMING001",
            "speed_kmph": 100,
            "lane_offset_m": 0.8,
            "object_distance_m": 30
        }
        
        start = time.perf_counter()
        
        # Full pipeline
        vehicle_state, _ = deterministic_fusion.get_vehicle_state(scenario)
        ldw_result = ldw_controller.evaluate(vehicle_state)
        fcw_result = fcw_controller.evaluate(vehicle_state)
        
        can_msg = CANEncoder.encode_adas_status(
            ldw_active=ldw_result.is_active,
            fcw_active=fcw_result.is_active
        )
        can_bus.send(can_msg)
        received = can_bus.receive(0x200)
        decoded = CANDecoder.decode_adas_status(received)
        
        end = time.perf_counter()
        latency_ms = (end - start) * 1000
        
        # Should complete in under 10ms
        assert latency_ms < 10, f"Pipeline took {latency_ms:.2f}ms"
