"""
Configuration Loader Module

Provides a singleton ConfigLoader class for managing ADAS configuration.
Loads, validates, and provides access to configuration parameters from JSON files.

Author: ADAS Testing Framework
"""

import json
from pathlib import Path
from typing import Any, Dict, Optional


class ConfigValidationError(Exception):
    """Raised when configuration validation fails."""
    pass


class ConfigLoader:
    """
    Singleton configuration loader for ADAS testing framework.
    
    Loads configuration from JSON file and provides easy access to nested values.
    Validates all required configuration keys and value types.
    
    Example:
        config = ConfigLoader("config/adas_config.json")
        min_speed = config.get("features.ldw.min_speed_kmph")
    """
    
    _instance: Optional['ConfigLoader'] = None
    _config: Dict[str, Any] = {}
    _config_path: Optional[Path] = None
    
    def __new__(cls, config_path: Optional[str] = None) -> 'ConfigLoader':
        """
        Singleton pattern - returns existing instance or creates new one.
        
        Args:
            config_path: Path to JSON configuration file.
            
        Returns:
            ConfigLoader instance.
        """
        if cls._instance is None:
            cls._instance = super().__new__(cls)
        return cls._instance
    
    def __init__(self, config_path: Optional[str] = None) -> None:
        """
        Initialize the configuration loader.
        
        Args:
            config_path: Path to JSON configuration file.
        """
        if config_path and (self._config_path is None or str(self._config_path) != config_path):
            self._config_path = Path(config_path)
            self.load()
    
    def load(self) -> Dict[str, Any]:
        """
        Load configuration from JSON file.
        
        Returns:
            Dictionary containing configuration data.
            
        Raises:
            FileNotFoundError: If configuration file doesn't exist.
            json.JSONDecodeError: If JSON is malformed.
            ConfigValidationError: If configuration is invalid.
        """
        if self._config_path is None:
            raise ConfigValidationError("No configuration path specified")
        
        if not self._config_path.exists():
            raise FileNotFoundError(f"Configuration file not found: {self._config_path}")
        
        with open(self._config_path, 'r', encoding='utf-8') as f:
            self._config = json.load(f)
        
        self.validate()
        return self._config
    
    def get(self, key_path: str, default: Any = None) -> Any:
        """
        Get a configuration value using dot notation.
        
        Args:
            key_path: Dot-separated path to config key (e.g., "features.ldw.min_speed_kmph").
            default: Default value if key not found.
            
        Returns:
            Configuration value or default if not found.
            
        Example:
            >>> config.get("features.ldw.min_speed_kmph")
            60
            >>> config.get("features.ldw.nonexistent", 0)
            0
        """
        keys = key_path.split('.')
        value = self._config
        
        for key in keys:
            if isinstance(value, dict) and key in value:
                value = value[key]
            else:
                return default
        
        return value
    
    def get_all(self) -> Dict[str, Any]:
        """
        Get the entire configuration dictionary.
        
        Returns:
            Complete configuration dictionary.
        """
        return self._config.copy()
    
    def validate(self) -> bool:
        """
        Validate configuration structure and values.
        
        Checks for:
        - Required top-level keys
        - Required feature parameters
        - Valid value types and ranges
        
        Returns:
            True if valid.
            
        Raises:
            ConfigValidationError: If validation fails.
        """
        required_keys = ['features', 'simulation', 'testing']
        
        # Check required top-level keys
        for key in required_keys:
            if key not in self._config:
                raise ConfigValidationError(f"Missing required config section: {key}")
        
        # Validate LDW configuration
        ldw_config = self.get("features.ldw")
        if ldw_config is None:
            raise ConfigValidationError("Missing LDW configuration")
        
        self._validate_ldw_config(ldw_config)
        
        # Validate FCW configuration
        fcw_config = self.get("features.fcw")
        if fcw_config is None:
            raise ConfigValidationError("Missing FCW configuration")
        
        self._validate_fcw_config(fcw_config)
        
        # Validate simulation configuration
        sim_config = self.get("simulation")
        self._validate_simulation_config(sim_config)
        
        # Validate testing configuration
        test_config = self.get("testing")
        self._validate_testing_config(test_config)
        
        return True
    
    def _validate_ldw_config(self, config: Dict[str, Any]) -> None:
        """Validate LDW feature configuration."""
        required = ['enabled', 'min_speed_kmph', 'lane_offset_threshold_m', 'activation_delay_ms']
        
        for key in required:
            if key not in config:
                raise ConfigValidationError(f"Missing LDW config key: {key}")
        
        if not isinstance(config['enabled'], bool):
            raise ConfigValidationError("LDW 'enabled' must be boolean")
        
        if not isinstance(config['min_speed_kmph'], (int, float)) or config['min_speed_kmph'] < 0:
            raise ConfigValidationError("LDW 'min_speed_kmph' must be a positive number")
        
        if not isinstance(config['lane_offset_threshold_m'], (int, float)) or config['lane_offset_threshold_m'] <= 0:
            raise ConfigValidationError("LDW 'lane_offset_threshold_m' must be a positive number")
        
        if not isinstance(config['activation_delay_ms'], (int, float)) or config['activation_delay_ms'] < 0:
            raise ConfigValidationError("LDW 'activation_delay_ms' must be non-negative")
    
    def _validate_fcw_config(self, config: Dict[str, Any]) -> None:
        """Validate FCW feature configuration."""
        required = ['enabled', 'min_speed_kmph', 'safe_distance_m', 'reaction_time_ms']
        
        for key in required:
            if key not in config:
                raise ConfigValidationError(f"Missing FCW config key: {key}")
        
        if not isinstance(config['enabled'], bool):
            raise ConfigValidationError("FCW 'enabled' must be boolean")
        
        if not isinstance(config['min_speed_kmph'], (int, float)) or config['min_speed_kmph'] < 0:
            raise ConfigValidationError("FCW 'min_speed_kmph' must be a positive number")
        
        if not isinstance(config['safe_distance_m'], (int, float)) or config['safe_distance_m'] <= 0:
            raise ConfigValidationError("FCW 'safe_distance_m' must be a positive number")
        
        if not isinstance(config['reaction_time_ms'], (int, float)) or config['reaction_time_ms'] < 0:
            raise ConfigValidationError("FCW 'reaction_time_ms' must be non-negative")
    
    def _validate_simulation_config(self, config: Dict[str, Any]) -> None:
        """Validate simulation configuration."""
        required = ['sensor_noise_enabled', 'max_noise_percentage', 'sensor_failure_rate']
        
        for key in required:
            if key not in config:
                raise ConfigValidationError(f"Missing simulation config key: {key}")
        
        if not isinstance(config['sensor_noise_enabled'], bool):
            raise ConfigValidationError("Simulation 'sensor_noise_enabled' must be boolean")
        
        if not isinstance(config['max_noise_percentage'], (int, float)) or not 0 <= config['max_noise_percentage'] <= 100:
            raise ConfigValidationError("Simulation 'max_noise_percentage' must be between 0 and 100")
        
        if not isinstance(config['sensor_failure_rate'], (int, float)) or not 0 <= config['sensor_failure_rate'] <= 1:
            raise ConfigValidationError("Simulation 'sensor_failure_rate' must be between 0 and 1")
    
    def _validate_testing_config(self, config: Dict[str, Any]) -> None:
        """Validate testing configuration."""
        required = ['num_scenarios', 'include_edge_cases']
        
        for key in required:
            if key not in config:
                raise ConfigValidationError(f"Missing testing config key: {key}")
        
        if not isinstance(config['num_scenarios'], int) or config['num_scenarios'] < 1:
            raise ConfigValidationError("Testing 'num_scenarios' must be a positive integer")
        
        if not isinstance(config['include_edge_cases'], bool):
            raise ConfigValidationError("Testing 'include_edge_cases' must be boolean")
    
    @classmethod
    def reset(cls) -> None:
        """
        Reset the singleton instance.
        
        Useful for testing or switching configuration files.
        """
        cls._instance = None
        cls._config = {}
        cls._config_path = None
