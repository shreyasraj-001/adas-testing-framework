"""
Test Logger Module

Provides structured JSON logging for ADAS test execution.
Logs scenario inputs, outputs, decisions, and timing information.

Author: ADAS Testing Framework
"""

import json
import logging
from datetime import datetime
from pathlib import Path
from typing import Any, Dict, Optional


class TestLogger:
    """
    Structured logger for ADAS test execution.
    
    Logs all test execution details in JSON format for easy parsing
    and traceability. Creates timestamped log files.
    
    Example:
        logger = TestLogger("logs")
        logger.log_scenario("SC001", inputs, outputs, decision)
    """
    
    def __init__(self, log_dir: str = "logs") -> None:
        """
        Initialize the test logger.
        
        Args:
            log_dir: Directory for log files.
        """
        self.log_dir = Path(log_dir)
        self.log_dir.mkdir(parents=True, exist_ok=True)
        
        # Create timestamped log filename
        timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        self.log_file = self.log_dir / f"adas_test_{timestamp}.log"
        
        # Configure Python logger
        self.logger = logging.getLogger("ADAS_Test")
        self.logger.setLevel(logging.DEBUG)
        
        # Clear existing handlers
        self.logger.handlers = []
        
        # File handler for JSON logs
        file_handler = logging.FileHandler(self.log_file, encoding='utf-8')
        file_handler.setLevel(logging.DEBUG)
        file_handler.setFormatter(logging.Formatter('%(message)s'))
        self.logger.addHandler(file_handler)
        
        # Console handler for important messages
        console_handler = logging.StreamHandler()
        console_handler.setLevel(logging.WARNING)
        console_handler.setFormatter(
            logging.Formatter('[%(levelname)s] %(message)s')
        )
        self.logger.addHandler(console_handler)
        
        # Log session start
        self._log_event("SESSION_START", {"log_file": str(self.log_file)})
    
    def _log_event(self, event_type: str, data: Dict[str, Any]) -> None:
        """
        Log an event in JSON format.
        
        Args:
            event_type: Type of event being logged.
            data: Event data dictionary.
        """
        log_entry = {
            "timestamp": datetime.now().isoformat(),
            "event_type": event_type,
            **data
        }
        self.logger.debug(json.dumps(log_entry))
    
    def log_scenario(
        self,
        scenario_id: str,
        inputs: Dict[str, Any],
        sensor_output: Dict[str, Any],
        adas_decision: Dict[str, Any],
        result: str,
        execution_time_ms: float,
        test_name: Optional[str] = None
    ) -> None:
        """
        Log complete test scenario execution.
        
        Args:
            scenario_id: Unique scenario identifier.
            inputs: Input values (speed, offset, distance).
            sensor_output: Simulated sensor readings.
            adas_decision: ADAS controller decisions.
            result: Test result ("PASS" or "FAIL").
            execution_time_ms: Execution time in milliseconds.
            test_name: Optional test function name.
        """
        data = {
            "test_name": test_name or "unknown",
            "scenario_id": scenario_id,
            "inputs": inputs,
            "sensor_output": sensor_output,
            "adas_decision": adas_decision,
            "result": result,
            "execution_time_ms": round(execution_time_ms, 2)
        }
        self._log_event("TEST_EXECUTION", data)
    
    def log_failure(
        self,
        scenario_id: str,
        expected: Dict[str, Any],
        actual: Dict[str, Any],
        reason: str,
        test_name: Optional[str] = None
    ) -> None:
        """
        Log test failure with detailed context.
        
        Args:
            scenario_id: Unique scenario identifier.
            expected: Expected test results.
            actual: Actual test results.
            reason: Reason for failure.
            test_name: Optional test function name.
        """
        data = {
            "test_name": test_name or "unknown",
            "scenario_id": scenario_id,
            "expected": expected,
            "actual": actual,
            "reason": reason
        }
        self._log_event("TEST_FAILURE", data)
        self.logger.warning(f"Test failed: {scenario_id} - {reason}")
    
    def log_warning(self, scenario_id: str, message: str) -> None:
        """
        Log a warning during test execution.
        
        Args:
            scenario_id: Scenario context.
            message: Warning message.
        """
        data = {
            "scenario_id": scenario_id,
            "message": message
        }
        self._log_event("WARNING", data)
        self.logger.warning(f"[{scenario_id}] {message}")
    
    def log_error(self, scenario_id: str, error: str, exception: Optional[Exception] = None) -> None:
        """
        Log an error during test execution.
        
        Args:
            scenario_id: Scenario context.
            error: Error description.
            exception: Optional exception object.
        """
        data = {
            "scenario_id": scenario_id,
            "error": error,
            "exception_type": type(exception).__name__ if exception else None,
            "exception_message": str(exception) if exception else None
        }
        self._log_event("ERROR", data)
        self.logger.error(f"[{scenario_id}] {error}")
    
    def log_config(self, config: Dict[str, Any]) -> None:
        """
        Log the configuration used for testing.
        
        Args:
            config: Configuration dictionary.
        """
        self._log_event("CONFIG_LOADED", {"config": config})
    
    def log_summary(
        self,
        total: int,
        passed: int,
        failed: int,
        skipped: int,
        duration_seconds: float
    ) -> None:
        """
        Log test session summary.
        
        Args:
            total: Total tests run.
            passed: Tests passed.
            failed: Tests failed.
            skipped: Tests skipped.
            duration_seconds: Total execution time.
        """
        data = {
            "total": total,
            "passed": passed,
            "failed": failed,
            "skipped": skipped,
            "duration_seconds": round(duration_seconds, 2),
            "pass_rate": round(passed / total * 100, 1) if total > 0 else 0
        }
        self._log_event("SESSION_SUMMARY", data)
    
    def close(self) -> None:
        """Close the logger and flush all handlers."""
        self._log_event("SESSION_END", {})
        for handler in self.logger.handlers:
            handler.close()


# Global logger instance
_global_logger: Optional[TestLogger] = None


def get_logger(log_dir: str = "logs") -> TestLogger:
    """
    Get or create the global logger instance.
    
    Args:
        log_dir: Directory for log files.
        
    Returns:
        TestLogger instance.
    """
    global _global_logger
    if _global_logger is None:
        _global_logger = TestLogger(log_dir)
    return _global_logger


def reset_logger() -> None:
    """Reset the global logger instance."""
    global _global_logger
    if _global_logger:
        _global_logger.close()
    _global_logger = None
