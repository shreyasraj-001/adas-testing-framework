# ADAS Automation Testing Framework

A production-grade **Advanced Driver Assistance Systems (ADAS)** automation testing framework built in Python. Validates Lane Departure Warning (LDW) and Forward Collision Warning (FCW) features using synthetic test data, simulated sensors, and CAN communication.

## 🎯 Features Validated

### Lane Departure Warning (LDW)
- Detects lane departures (left/right) when offset exceeds threshold
- Requires minimum speed (60 km/h) for activation
- Configurable lane offset threshold (default: 0.5m)
- Sub-100ms decision time

### Forward Collision Warning (FCW)
- Warns when forward object distance is below safe threshold
- Time-To-Collision (TTC) calculation
- Requires minimum speed (30 km/h) for activation
- Configurable safe distance (default: 50m)

## 🏗️ Architecture

```
adas_automation_framework/
├── config/
│   └── adas_config.json         # All configurable parameters
├── scenarios/
│   └── generated/               # Auto-generated test scenarios
├── src/
│   ├── simulation/
│   │   ├── vehicle_state.py     # Vehicle state model
│   │   └── sensor_simulator.py  # Camera & radar simulation
│   ├── adas_logic/
│   │   ├── ldw_controller.py    # Lane Departure Warning
│   │   └── fcw_controller.py    # Forward Collision Warning
│   ├── communication/
│   │   └── can_simulator.py     # CAN message encoding/decoding
│   └── utils/
│       ├── config_loader.py     # Configuration management
│       ├── dataset_generator.py # Scenario generation
│       └── logger.py            # Structured logging
├── tests/
│   ├── conftest.py              # PyTest fixtures
│   ├── ldw/                     # LDW test suite
│   ├── fcw/                     # FCW test suite
│   └── test_integration.py      # End-to-end tests
├── reports/                     # HTML test reports
└── logs/                        # Execution logs
```

## 🚀 Quick Start

### Setup
```bash
# Clone and setup
cd adas_automation_framework
python -m venv venv

# Windows
venv\Scripts\activate
pip install pytest pytest-html numpy

# Linux/Mac
source venv/bin/activate
pip install pytest pytest-html numpy
```

### Generate Test Scenarios
```bash
python -m src.utils.dataset_generator
```

### Run All Tests
```bash
pytest tests/ --html=reports/report.html --self-contained-html -v
```

### Run Specific Tests
```bash
# LDW tests only
pytest tests/ldw/ -v

# FCW tests only
pytest tests/fcw/ -v

# Integration tests
pytest tests/test_integration.py -v

# Timing tests
pytest -m timing -v

# Boundary tests
pytest -m boundary -v
```

## ⚙️ Configuration

Edit `config/adas_config.json` to customize thresholds:

```json
{
  "features": {
    "ldw": {
      "enabled": true,
      "min_speed_kmph": 60,
      "lane_offset_threshold_m": 0.5,
      "activation_delay_ms": 100
    },
    "fcw": {
      "enabled": true,
      "min_speed_kmph": 30,
      "safe_distance_m": 50,
      "reaction_time_ms": 200
    }
  },
  "simulation": {
    "sensor_noise_enabled": true,
    "max_noise_percentage": 5,
    "sensor_failure_rate": 0.02
  },
  "testing": {
    "num_scenarios": 100,
    "include_edge_cases": true,
    "random_seed": 42
  }
}
```

## 📊 Test Scenarios

The framework generates 5 categories of test scenarios:

| Category | % | Description |
|----------|---|-------------|
| Normal | 60% | Safe driving (no warnings) |
| LDW Trigger | 15% | Lane departure events |
| FCW Trigger | 15% | Forward collision events |
| Boundary | 5% | Exact threshold values |
| Edge Cases | 5% | Combined triggers, anomalies |

## 🔬 Testing Strategy

### Functional Tests
- Validate ADAS logic under normal and trigger conditions
- Verify correct activation/deactivation behavior
- Test sensor fusion and decision making

### Boundary Tests
- Exact threshold values (speed, offset, distance)
- Just above/below thresholds
- Zero value handling

### Integration Tests
- End-to-end pipeline validation
- Scenario → Sensor → ADAS → CAN → Decode flow
- Timing constraint verification

## 📈 Test Report

After running tests, view the HTML report:
- **Location**: `reports/report.html`
- **Contents**: Test results, execution times, pass/fail summary

## 🛠️ Technical Stack

- **Python 3.10+**
- **pytest** - Test automation
- **pytest-html** - HTML reporting
- **numpy** - Numerical operations (optional)

## 📚 Key Concepts

### Data Flow
1. **Config Loading** → Thresholds and parameters
2. **Scenario Generation** → Synthetic test data
3. **Sensor Simulation** → Camera/radar readings with noise
4. **ADAS Evaluation** → LDW/FCW decision logic
5. **CAN Communication** → Message encoding/decoding
6. **Validation** → Test assertions and logging

### Sensor Fusion
Combines camera (lane detection) and radar (object distance) data:
- Adds configurable sensor noise (±5%)
- Simulates sensor failures
- Provides vehicle state for ADAS evaluation

### CAN Simulation
Simulates automotive CAN bus communication:
- Message encoding (status → binary)
- Transmission with configurable delays
- Message loss/corruption simulation
- Decoding and validation

## 📝 License

MIT License - Free for educational and commercial use.

---

Built following automotive testing best practices for HARMAN, Bosch, and Continental-style ADAS validation.
