"""
PyTest Configuration and Fixtures

Provides shared fixtures for ADAS test suites.
Includes configuration, scenario loading, and controller setup.

Author: ADAS Testing Framework
"""

import csv
import time
from pathlib import Path
from typing import Any, Dict, Generator, List

import pytest

# Add src to path for imports
import sys
project_root = Path(__file__).parent.parent
sys.path.insert(0, str(project_root))

from src.utils.config_loader import ConfigLoader
from src.utils.dataset_generator import DatasetGenerator, Scenario
from src.utils.logger import TestLogger, get_logger, reset_logger
from src.simulation.vehicle_state import VehicleState
from src.simulation.sensor_simulator import (
    CameraSensor, RadarSensor, SensorFusion, DeterministicSensorFusion
)
from src.adas_logic.ldw_controller import LDWController
from src.adas_logic.fcw_controller import FCWController
from src.communication.can_simulator import CANBus, CANEncoder, CANDecoder


# -------------------- Configuration Fixtures --------------------

@pytest.fixture(scope="session")
def config_path() -> str:
    """Path to configuration file."""
    return str(project_root / "config" / "adas_config.json")


@pytest.fixture(scope="session")
def config(config_path: str) -> ConfigLoader:
    """Load configuration for entire test session."""
    ConfigLoader.reset()  # Reset singleton for clean test state
    return ConfigLoader(config_path)


@pytest.fixture(scope="session")
def scenarios_path() -> str:
    """Path to scenarios CSV file."""
    return str(project_root / "scenarios" / "generated" / "test_scenarios.csv")


# -------------------- Scenario Fixtures --------------------

@pytest.fixture(scope="session")
def all_scenarios(config: ConfigLoader, scenarios_path: str) -> List[Scenario]:
    """
    Load or generate all test scenarios.
    
    If scenarios file doesn't exist, generates it first.
    """
    path = Path(scenarios_path)
    
    if not path.exists():
        # Generate scenarios
        generator = DatasetGenerator(config)
        generator.generate()
        generator.export_csv(scenarios_path)
    
    # Load scenarios
    generator = DatasetGenerator(config)
    return generator.load_scenarios(scenarios_path)


@pytest.fixture(scope="session")
def normal_scenarios(all_scenarios: List[Scenario]) -> List[Scenario]:
    """Scenarios where no warnings expected."""
    return [s for s in all_scenarios if s.category == "normal"]


@pytest.fixture(scope="session")
def ldw_trigger_scenarios(all_scenarios: List[Scenario]) -> List[Scenario]:
    """Scenarios that should trigger LDW."""
    return [s for s in all_scenarios if s.category == "ldw_trigger"]


@pytest.fixture(scope="session")
def fcw_trigger_scenarios(all_scenarios: List[Scenario]) -> List[Scenario]:
    """Scenarios that should trigger FCW."""
    return [s for s in all_scenarios if s.category == "fcw_trigger"]


@pytest.fixture(scope="session")
def boundary_scenarios(all_scenarios: List[Scenario]) -> List[Scenario]:
    """Boundary value test scenarios."""
    return [s for s in all_scenarios if s.category == "boundary"]


@pytest.fixture(scope="session")
def edge_case_scenarios(all_scenarios: List[Scenario]) -> List[Scenario]:
    """Edge case scenarios."""
    return [s for s in all_scenarios if s.category == "edge_case"]


# -------------------- Sensor Fixtures --------------------

@pytest.fixture
def camera_sensor() -> CameraSensor:
    """Deterministic camera sensor (no noise for testing)."""
    return CameraSensor(noise_enabled=False, failure_rate=0)


@pytest.fixture
def radar_sensor() -> RadarSensor:
    """Deterministic radar sensor (no noise for testing)."""
    return RadarSensor(noise_enabled=False, failure_rate=0)


@pytest.fixture
def sensor_fusion(camera_sensor: CameraSensor, radar_sensor: RadarSensor) -> SensorFusion:
    """Sensor fusion with deterministic sensors."""
    return SensorFusion(camera_sensor, radar_sensor)


@pytest.fixture
def deterministic_fusion() -> DeterministicSensorFusion:
    """Completely deterministic sensor fusion."""
    return DeterministicSensorFusion()


# -------------------- Controller Fixtures --------------------

@pytest.fixture
def ldw_controller(config: ConfigLoader) -> LDWController:
    """LDW controller initialized with test configuration."""
    return LDWController(config)


@pytest.fixture
def fcw_controller(config: ConfigLoader) -> FCWController:
    """FCW controller initialized with test configuration."""
    return FCWController(config)


# -------------------- Communication Fixtures --------------------

@pytest.fixture
def can_bus() -> CANBus:
    """Deterministic CAN bus (no delays or errors)."""
    return CANBus(delay_ms=0, loss_rate=0, error_rate=0)


@pytest.fixture
def can_encoder() -> type:
    """CAN encoder class."""
    return CANEncoder


@pytest.fixture
def can_decoder() -> type:
    """CAN decoder class."""
    return CANDecoder


# -------------------- Logging Fixtures --------------------

@pytest.fixture(scope="session")
def test_logger() -> Generator[TestLogger, None, None]:
    """Session-scoped test logger."""
    logger = get_logger(str(project_root / "logs"))
    yield logger
    logger.close()
    reset_logger()


# -------------------- Utility Fixtures --------------------

@pytest.fixture
def vehicle_state_factory():
    """Factory for creating VehicleState objects."""
    def create(
        speed_kmph: float = 80,
        lane_offset_m: float = 0,
        object_distance_m: float = 100,
        scenario_id: str = "TEST001"
    ) -> VehicleState:
        return VehicleState(
            speed_kmph=speed_kmph,
            lane_offset_m=lane_offset_m,
            object_distance_m=object_distance_m,
            scenario_id=scenario_id
        )
    return create


@pytest.fixture
def scenario_to_vehicle_state():
    """Convert scenario to VehicleState."""
    def convert(scenario: Scenario) -> VehicleState:
        return VehicleState(
            speed_kmph=scenario.speed_kmph,
            lane_offset_m=scenario.lane_offset_m,
            object_distance_m=scenario.object_distance_m,
            scenario_id=scenario.scenario_id
        )
    return convert


# -------------------- PyTest Configuration --------------------

def pytest_configure(config):
    """Register custom markers."""
    config.addinivalue_line("markers", "functional: Functional test cases")
    config.addinivalue_line("markers", "boundary: Boundary value test cases")
    config.addinivalue_line("markers", "regression: Regression test cases")
    config.addinivalue_line("markers", "timing: Timing constraint test cases")
    config.addinivalue_line("markers", "integration: Integration test cases")
    config.addinivalue_line("markers", "ldw: Lane Departure Warning tests")
    config.addinivalue_line("markers", "fcw: Forward Collision Warning tests")


def pytest_html_report_title(report):
    """Set HTML report title."""
    report.title = "ADAS Automation Testing Framework - Test Report"
