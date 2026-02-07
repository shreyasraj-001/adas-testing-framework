"""
Dataset Generator Module

Generates realistic test scenarios for ADAS testing.
Creates 5 categories of scenarios: normal, LDW trigger, FCW trigger, boundary, and edge cases.

Author: ADAS Testing Framework
"""

import csv
import random
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path
from typing import Any, Dict, List, Optional

from .config_loader import ConfigLoader


@dataclass
class Scenario:
    """
    Represents a single test scenario.
    
    Attributes:
        scenario_id: Unique identifier (e.g., "SC001").
        speed_kmph: Vehicle speed in km/h.
        lane_offset_m: Lane offset in meters (+ is right, - is left).
        object_distance_m: Distance to object ahead in meters.
        expected_ldw: Whether LDW should activate.
        expected_fcw: Whether FCW should activate.
        description: Human-readable scenario description.
        category: Scenario category (normal, ldw_trigger, fcw_trigger, boundary, edge_case).
    """
    scenario_id: str
    speed_kmph: float
    lane_offset_m: float
    object_distance_m: float
    expected_ldw: bool
    expected_fcw: bool
    description: str
    category: str
    
    def to_dict(self) -> Dict[str, Any]:
        """Convert scenario to dictionary."""
        return {
            "scenario_id": self.scenario_id,
            "speed_kmph": self.speed_kmph,
            "lane_offset_m": self.lane_offset_m,
            "object_distance_m": self.object_distance_m,
            "expected_ldw": self.expected_ldw,
            "expected_fcw": self.expected_fcw,
            "description": self.description,
            "category": self.category
        }


class DatasetGenerator:
    """
    Generates test scenarios for ADAS validation.
    
    Creates balanced datasets with:
    - 60% Normal operating scenarios
    - 15% LDW trigger scenarios
    - 15% FCW trigger scenarios
    - 5% Boundary value scenarios
    - 5% Edge case scenarios
    
    Example:
        generator = DatasetGenerator(config)
        scenarios = generator.generate()
        generator.export_csv("scenarios/generated/test_scenarios.csv")
    """
    
    def __init__(self, config: ConfigLoader) -> None:
        """
        Initialize dataset generator.
        
        Args:
            config: Configuration loader instance.
        """
        self.config = config
        self.scenarios: List[Scenario] = []
        
        # Load thresholds from config
        self.ldw_min_speed = config.get("features.ldw.min_speed_kmph", 60)
        self.ldw_threshold = config.get("features.ldw.lane_offset_threshold_m", 0.5)
        self.fcw_min_speed = config.get("features.fcw.min_speed_kmph", 30)
        self.fcw_safe_distance = config.get("features.fcw.safe_distance_m", 50)
        
        # Set random seed for reproducibility
        self.seed = config.get("testing.random_seed", 42)
        random.seed(self.seed)
    
    def generate(self, num_scenarios: Optional[int] = None) -> List[Scenario]:
        """
        Generate test scenarios across all categories.
        
        Args:
            num_scenarios: Number of scenarios to generate (overrides config).
            
        Returns:
            List of generated scenarios.
        """
        if num_scenarios is None:
            num_scenarios = self.config.get("testing.num_scenarios", 100)
        
        self.scenarios = []
        
        # Calculate counts for each category
        normal_count = int(num_scenarios * 0.60)
        ldw_trigger_count = int(num_scenarios * 0.15)
        fcw_trigger_count = int(num_scenarios * 0.15)
        boundary_count = int(num_scenarios * 0.05)
        edge_case_count = num_scenarios - normal_count - ldw_trigger_count - fcw_trigger_count - boundary_count
        
        # Generate scenarios by category
        self._generate_normal_scenarios(normal_count)
        self._generate_ldw_trigger_scenarios(ldw_trigger_count)
        self._generate_fcw_trigger_scenarios(fcw_trigger_count)
        self._generate_boundary_scenarios(boundary_count)
        
        if self.config.get("testing.include_edge_cases", True):
            self._generate_edge_case_scenarios(edge_case_count)
        
        # Shuffle scenarios
        random.shuffle(self.scenarios)
        
        # Reassign sequential IDs after shuffle
        for i, scenario in enumerate(self.scenarios):
            scenario.scenario_id = f"SC{i+1:03d}"
        
        return self.scenarios
    
    def _generate_normal_scenarios(self, count: int) -> None:
        """Generate normal operating scenarios (no warnings expected)."""
        for i in range(count):
            # Speed between 60-120 km/h
            speed = random.uniform(self.ldw_min_speed, 120)
            
            # Lane offset within threshold
            offset = random.uniform(-self.ldw_threshold * 0.6, self.ldw_threshold * 0.6)
            
            # Object distance beyond safe distance
            distance = random.uniform(self.fcw_safe_distance * 1.2, 150)
            
            scenario = Scenario(
                scenario_id=f"NORM{i+1:03d}",
                speed_kmph=round(speed, 1),
                lane_offset_m=round(offset, 2),
                object_distance_m=round(distance, 1),
                expected_ldw=False,
                expected_fcw=False,
                description=f"Normal highway driving at {round(speed)}km/h",
                category="normal"
            )
            self.scenarios.append(scenario)
    
    def _generate_ldw_trigger_scenarios(self, count: int) -> None:
        """Generate scenarios that should trigger LDW."""
        for i in range(count):
            # Speed above minimum
            speed = random.uniform(self.ldw_min_speed + 5, 120)
            
            # Lane offset beyond threshold (positive or negative)
            if random.random() > 0.5:
                offset = random.uniform(self.ldw_threshold + 0.1, 1.0)
                direction = "right"
            else:
                offset = random.uniform(-1.0, -self.ldw_threshold - 0.1)
                direction = "left"
            
            # Object distance safe (no FCW)
            distance = random.uniform(self.fcw_safe_distance * 1.5, 150)
            
            scenario = Scenario(
                scenario_id=f"LDW{i+1:03d}",
                speed_kmph=round(speed, 1),
                lane_offset_m=round(offset, 2),
                object_distance_m=round(distance, 1),
                expected_ldw=True,
                expected_fcw=False,
                description=f"{direction.capitalize()} lane departure at {round(speed)}km/h",
                category="ldw_trigger"
            )
            self.scenarios.append(scenario)
    
    def _generate_fcw_trigger_scenarios(self, count: int) -> None:
        """Generate scenarios that should trigger FCW."""
        for i in range(count):
            # Speed above FCW minimum
            speed = random.uniform(self.fcw_min_speed + 10, 100)
            
            # Lane offset within threshold (no LDW)
            offset = random.uniform(-self.ldw_threshold * 0.5, self.ldw_threshold * 0.5)
            
            # Object distance below safe threshold
            distance = random.uniform(15, self.fcw_safe_distance - 5)
            
            scenario = Scenario(
                scenario_id=f"FCW{i+1:03d}",
                speed_kmph=round(speed, 1),
                lane_offset_m=round(offset, 2),
                object_distance_m=round(distance, 1),
                expected_ldw=False,
                expected_fcw=True,
                description=f"Object {round(distance)}m ahead at {round(speed)}km/h",
                category="fcw_trigger"
            )
            self.scenarios.append(scenario)
    
    def _generate_boundary_scenarios(self, count: int) -> None:
        """Generate boundary value test scenarios."""
        # Exact threshold scenarios
        boundary_cases = [
            # Exactly at LDW speed threshold, offset at threshold
            (self.ldw_min_speed, self.ldw_threshold, 100, False, False, 
             "Exactly at LDW speed and offset thresholds"),
            
            # Just above LDW speed, offset just above threshold
            (self.ldw_min_speed + 0.1, self.ldw_threshold + 0.01, 100, True, False,
             "Just above LDW thresholds"),
            
            # At LDW speed, offset just below threshold
            (self.ldw_min_speed + 5, self.ldw_threshold - 0.01, 100, False, False,
             "Just below LDW offset threshold"),
            
            # Exactly at FCW distance threshold
            (60, 0.1, self.fcw_safe_distance, False, False,
             "Exactly at FCW safe distance"),
            
            # Just below FCW safe distance
            (60, 0.1, self.fcw_safe_distance - 0.1, False, True,
             "Just below FCW safe distance"),
            
            # Below LDW min speed with large offset (no trigger)
            (self.ldw_min_speed - 1, 0.8, 100, False, False,
             "Below LDW min speed - no trigger despite offset"),
            
            # Below FCW min speed with close object (no trigger)
            (self.fcw_min_speed - 1, 0.1, 30, False, False,
             "Below FCW min speed - no trigger despite distance"),
            
            # Zero speed edge case
            (0, 0.6, 20, False, False,
             "Vehicle stationary - no warnings"),
        ]
        
        for i, (speed, offset, distance, exp_ldw, exp_fcw, desc) in enumerate(boundary_cases[:count]):
            scenario = Scenario(
                scenario_id=f"BOUND{i+1:03d}",
                speed_kmph=speed,
                lane_offset_m=offset,
                object_distance_m=distance,
                expected_ldw=exp_ldw,
                expected_fcw=exp_fcw,
                description=desc,
                category="boundary"
            )
            self.scenarios.append(scenario)
        
        # Fill remaining count with random boundary variations
        remaining = count - len(boundary_cases[:count])
        for i in range(remaining):
            # Generate near-threshold values
            speed = self.ldw_min_speed + random.uniform(-2, 2)
            offset = self.ldw_threshold + random.uniform(-0.1, 0.1)
            distance = self.fcw_safe_distance + random.uniform(-5, 5)
            
            # Determine expected outcomes based on thresholds
            exp_ldw = (speed >= self.ldw_min_speed) and (abs(offset) > self.ldw_threshold)
            exp_fcw = (speed >= self.fcw_min_speed) and (distance < self.fcw_safe_distance)
            
            scenario = Scenario(
                scenario_id=f"BOUND{len(boundary_cases) + i + 1:03d}",
                speed_kmph=round(speed, 1),
                lane_offset_m=round(offset, 2),
                object_distance_m=round(distance, 1),
                expected_ldw=exp_ldw,
                expected_fcw=exp_fcw,
                description=f"Boundary variation near thresholds",
                category="boundary"
            )
            self.scenarios.append(scenario)
    
    def _generate_edge_case_scenarios(self, count: int) -> None:
        """Generate edge case scenarios (sensor noise, failures, simultaneous triggers)."""
        edge_cases = [
            # Simultaneous LDW + FCW trigger
            (80, 0.7, 35, True, True,
             "Simultaneous LDW and FCW trigger"),
            
            # Simultaneous trigger with opposite lane departure
            (90, -0.8, 40, True, True,
             "Left departure with collision warning"),
            
            # High speed with multiple triggers
            (120, 0.65, 45, True, True,
             "High speed lane departure and close object"),
            
            # Minimum values (just above thresholds)
            (self.ldw_min_speed, self.ldw_threshold + 0.01, self.fcw_safe_distance - 0.1, True, True,
             "All thresholds just exceeded"),
            
            # Maximum realistic values
            (130, 1.0, 10, True, True,
             "Maximum offset and minimum distance"),
        ]
        
        for i, (speed, offset, distance, exp_ldw, exp_fcw, desc) in enumerate(edge_cases[:count]):
            scenario = Scenario(
                scenario_id=f"EDGE{i+1:03d}",
                speed_kmph=speed,
                lane_offset_m=offset,
                object_distance_m=distance,
                expected_ldw=exp_ldw,
                expected_fcw=exp_fcw,
                description=desc,
                category="edge_case"
            )
            self.scenarios.append(scenario)
        
        # Fill remaining count
        remaining = count - len(edge_cases[:count])
        for i in range(remaining):
            # Random edge case combinations
            speed = random.uniform(self.ldw_min_speed, 130)
            offset = random.choice([
                random.uniform(self.ldw_threshold + 0.1, 1.0),
                random.uniform(-1.0, -self.ldw_threshold - 0.1)
            ])
            distance = random.uniform(10, self.fcw_safe_distance - 5)
            
            scenario = Scenario(
                scenario_id=f"EDGE{len(edge_cases) + i + 1:03d}",
                speed_kmph=round(speed, 1),
                lane_offset_m=round(offset, 2),
                object_distance_m=round(distance, 1),
                expected_ldw=True,
                expected_fcw=True,
                description="Combined trigger edge case",
                category="edge_case"
            )
            self.scenarios.append(scenario)
    
    def export_csv(self, filepath: str) -> str:
        """
        Export scenarios to CSV file.
        
        Args:
            filepath: Path for output CSV file.
            
        Returns:
            Absolute path to created file.
        """
        output_path = Path(filepath)
        output_path.parent.mkdir(parents=True, exist_ok=True)
        
        with open(output_path, 'w', newline='', encoding='utf-8') as f:
            writer = csv.writer(f)
            
            # Write header
            writer.writerow([
                'scenario_id', 'speed_kmph', 'lane_offset_m', 'object_distance_m',
                'expected_ldw', 'expected_fcw', 'description', 'category'
            ])
            
            # Write data
            for scenario in self.scenarios:
                writer.writerow([
                    scenario.scenario_id,
                    scenario.speed_kmph,
                    scenario.lane_offset_m,
                    scenario.object_distance_m,
                    str(scenario.expected_ldw).lower(),
                    str(scenario.expected_fcw).lower(),
                    scenario.description,
                    scenario.category
                ])
        
        return str(output_path.absolute())
    
    def load_scenarios(self, filepath: str) -> List[Scenario]:
        """
        Load scenarios from CSV file.
        
        Args:
            filepath: Path to CSV file.
            
        Returns:
            List of loaded scenarios.
        """
        self.scenarios = []
        file_path = Path(filepath)
        
        if not file_path.exists():
            raise FileNotFoundError(f"Scenario file not found: {filepath}")
        
        with open(file_path, 'r', encoding='utf-8') as f:
            reader = csv.DictReader(f)
            
            for row in reader:
                scenario = Scenario(
                    scenario_id=row['scenario_id'],
                    speed_kmph=float(row['speed_kmph']),
                    lane_offset_m=float(row['lane_offset_m']),
                    object_distance_m=float(row['object_distance_m']),
                    expected_ldw=row['expected_ldw'].lower() == 'true',
                    expected_fcw=row['expected_fcw'].lower() == 'true',
                    description=row['description'],
                    category=row['category']
                )
                self.scenarios.append(scenario)
        
        return self.scenarios
    
    def get_by_category(self, category: str) -> List[Scenario]:
        """
        Get scenarios by category.
        
        Args:
            category: Category name (normal, ldw_trigger, fcw_trigger, boundary, edge_case).
            
        Returns:
            Filtered list of scenarios.
        """
        return [s for s in self.scenarios if s.category == category]
    
    def get_metadata(self) -> Dict[str, Any]:
        """
        Get generation metadata.
        
        Returns:
            Dictionary with generation details.
        """
        category_counts = {}
        for scenario in self.scenarios:
            category_counts[scenario.category] = category_counts.get(scenario.category, 0) + 1
        
        return {
            "generated_at": datetime.now().isoformat(),
            "total_scenarios": len(self.scenarios),
            "category_counts": category_counts,
            "random_seed": self.seed,
            "config_snapshot": {
                "ldw_min_speed": self.ldw_min_speed,
                "ldw_threshold": self.ldw_threshold,
                "fcw_min_speed": self.fcw_min_speed,
                "fcw_safe_distance": self.fcw_safe_distance
            }
        }


# Module-level entry point for direct execution
if __name__ == "__main__":
    import sys
    import os
    from pathlib import Path
    
    # Find project root - when running as module, the cwd is the project root
    project_root = Path(os.getcwd())
    config_path = project_root / "config" / "adas_config.json"
    
    # Fallback: try relative to this file
    if not config_path.exists():
        current_dir = Path(__file__).parent
        project_root = current_dir.parent.parent  # src/utils -> src -> project root
        config_path = project_root / "config" / "adas_config.json"
    
    if not config_path.exists():
        print(f"Error: Configuration file not found at {config_path}")
        sys.exit(1)
    
    # Load config and generate scenarios
    config = ConfigLoader(str(config_path))
    generator = DatasetGenerator(config)
    
    scenarios = generator.generate()
    output_path = generator.export_csv(str(project_root / "scenarios" / "generated" / "test_scenarios.csv"))
    
    # Print summary
    metadata = generator.get_metadata()
    print(f"Generated {metadata['total_scenarios']} scenarios")
    print(f"Categories: {metadata['category_counts']}")
    print(f"Saved to: {output_path}")

