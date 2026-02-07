"""
CAN Communication Simulator Module

Simulates CAN bus communication for ADAS status messages.
Provides encoding, decoding, and bus simulation with delays.

Author: ADAS Testing Framework
"""

import random
import time
from dataclasses import dataclass, field
from typing import Any, Dict, List, Optional


@dataclass
class CANMessage:
    """
    Represents a CAN bus message.
    
    Attributes:
        can_id: CAN arbitration ID (e.g., 0x123).
        data: Message data payload as bytes.
        timestamp: When message was created.
        dlc: Data Length Code (number of bytes).
    """
    can_id: int
    data: bytes
    timestamp: float = field(default_factory=time.time)
    dlc: int = field(init=False)
    
    def __post_init__(self) -> None:
        """Calculate DLC from data length."""
        self.dlc = len(self.data)
    
    def to_dict(self) -> Dict[str, Any]:
        """Convert to dictionary representation."""
        return {
            "can_id": hex(self.can_id),
            "data": self.data.hex(),
            "dlc": self.dlc,
            "timestamp": self.timestamp
        }
    
    @classmethod
    def from_dict(cls, data: Dict[str, Any]) -> 'CANMessage':
        """Create CANMessage from dictionary."""
        can_id = int(data["can_id"], 16) if isinstance(data["can_id"], str) else data["can_id"]
        return cls(
            can_id=can_id,
            data=bytes.fromhex(data["data"]),
            timestamp=data.get("timestamp", time.time())
        )


class CANEncoder:
    """
    Encodes ADAS status to CAN message format.
    
    Message Format (CAN ID 0x200):
        Byte 0: LDW Status
            - 0x00: Inactive
            - 0x01: Active (left departure)
            - 0x02: Active (right departure)
            - 0xFF: Sensor failure
        Byte 1: FCW Status
            - 0x00: Inactive
            - 0x01: Active (warning)
            - 0x02: Active (critical)
            - 0xFF: Sensor failure
        Byte 2-3: Object distance (cm, big-endian)
        Byte 4-5: Vehicle speed (km/h * 10, big-endian)
        Byte 6: Lane offset (signed byte, cm + 128 bias)
        Byte 7: Reserved
    """
    
    ADAS_STATUS_CAN_ID = 0x200
    
    @staticmethod
    def encode_adas_status(
        ldw_active: bool,
        fcw_active: bool,
        ldw_direction: Optional[str] = None,
        object_distance_m: Optional[float] = None,
        speed_kmph: float = 0,
        lane_offset_m: float = 0
    ) -> CANMessage:
        """
        Encode ADAS status to CAN message.
        
        Args:
            ldw_active: Whether LDW is active.
            fcw_active: Whether FCW is active.
            ldw_direction: Direction of LDW ("left" or "right").
            object_distance_m: Distance to object in meters.
            speed_kmph: Vehicle speed in km/h.
            lane_offset_m: Lane offset in meters.
            
        Returns:
            CANMessage with encoded payload.
        """
        data = bytearray(8)
        
        # Byte 0: LDW Status
        if not ldw_active:
            data[0] = 0x00
        elif ldw_direction == "left":
            data[0] = 0x01
        else:  # right or unspecified
            data[0] = 0x02
        
        # Byte 1: FCW Status
        if not fcw_active:
            data[1] = 0x00
        elif object_distance_m is not None and object_distance_m < 30:
            data[1] = 0x02  # Critical
        else:
            data[1] = 0x01  # Warning
        
        # Bytes 2-3: Object distance in cm (big-endian)
        if object_distance_m is not None:
            distance_cm = int(min(object_distance_m * 100, 65535))
            data[2] = (distance_cm >> 8) & 0xFF
            data[3] = distance_cm & 0xFF
        else:
            data[2] = 0xFF
            data[3] = 0xFF
        
        # Bytes 4-5: Speed in km/h * 10 (big-endian)
        speed_scaled = int(min(speed_kmph * 10, 65535))
        data[4] = (speed_scaled >> 8) & 0xFF
        data[5] = speed_scaled & 0xFF
        
        # Byte 6: Lane offset in cm with 128 bias (allows -128 to +127 cm range)
        offset_cm = int(max(-128, min(127, lane_offset_m * 100)))
        data[6] = (offset_cm + 128) & 0xFF
        
        # Byte 7: Reserved
        data[7] = 0x00
        
        return CANMessage(
            can_id=CANEncoder.ADAS_STATUS_CAN_ID,
            data=bytes(data)
        )


class CANDecoder:
    """
    Decodes CAN messages to ADAS status.
    
    See CANEncoder for message format.
    """
    
    @staticmethod
    def decode_adas_status(message: CANMessage) -> Dict[str, Any]:
        """
        Decode CAN message to ADAS status dictionary.
        
        Args:
            message: CANMessage to decode.
            
        Returns:
            Dictionary with decoded ADAS status.
            
        Raises:
            ValueError: If message format is invalid.
        """
        if message.can_id != CANEncoder.ADAS_STATUS_CAN_ID:
            raise ValueError(f"Invalid CAN ID: expected {hex(CANEncoder.ADAS_STATUS_CAN_ID)}, got {hex(message.can_id)}")
        
        if len(message.data) < 8:
            raise ValueError(f"Invalid message length: expected 8 bytes, got {len(message.data)}")
        
        data = message.data
        
        # Decode LDW status
        ldw_byte = data[0]
        if ldw_byte == 0x00:
            ldw_active = False
            ldw_direction = None
        elif ldw_byte == 0x01:
            ldw_active = True
            ldw_direction = "left"
        elif ldw_byte == 0x02:
            ldw_active = True
            ldw_direction = "right"
        else:
            ldw_active = False
            ldw_direction = None
        
        # Decode FCW status
        fcw_byte = data[1]
        fcw_active = fcw_byte in (0x01, 0x02)
        fcw_critical = fcw_byte == 0x02
        
        # Decode object distance
        distance_raw = (data[2] << 8) | data[3]
        if distance_raw == 0xFFFF:
            object_distance_m = None
        else:
            object_distance_m = distance_raw / 100.0
        
        # Decode speed
        speed_raw = (data[4] << 8) | data[5]
        speed_kmph = speed_raw / 10.0
        
        # Decode lane offset
        offset_raw = data[6]
        lane_offset_m = (offset_raw - 128) / 100.0
        
        return {
            "ldw_active": ldw_active,
            "ldw_direction": ldw_direction,
            "fcw_active": fcw_active,
            "fcw_critical": fcw_critical,
            "object_distance_m": object_distance_m,
            "speed_kmph": speed_kmph,
            "lane_offset_m": lane_offset_m,
            "timestamp": message.timestamp
        }


class CANBus:
    """
    Simulates a CAN bus for message transmission.
    
    Features:
    - Message buffering
    - Transmission delays
    - Message loss simulation
    - Bit error simulation
    
    Example:
        bus = CANBus()
        bus.send(message)
        received = bus.receive(0x200)
    """
    
    def __init__(
        self,
        delay_ms: float = 0,
        loss_rate: float = 0,
        error_rate: float = 0
    ) -> None:
        """
        Initialize CAN bus simulator.
        
        Args:
            delay_ms: Transmission delay in milliseconds.
            loss_rate: Probability of message loss (0-1).
            error_rate: Probability of bit error (0-1).
        """
        self.delay_ms = delay_ms
        self.loss_rate = loss_rate
        self.error_rate = error_rate
        self._message_buffer: Dict[int, List[CANMessage]] = {}
        self._tx_count = 0
        self._rx_count = 0
        self._lost_count = 0
        self._error_count = 0
    
    def send(self, message: CANMessage, delay_ms: Optional[float] = None) -> bool:
        """
        Send a CAN message.
        
        Args:
            message: Message to send.
            delay_ms: Override default delay.
            
        Returns:
            True if message was sent successfully.
        """
        self._tx_count += 1
        
        # Simulate message loss
        if random.random() < self.loss_rate:
            self._lost_count += 1
            return False
        
        # Simulate transmission delay
        actual_delay = delay_ms if delay_ms is not None else self.delay_ms
        if actual_delay > 0:
            time.sleep(actual_delay / 1000)
        
        # Simulate bit errors
        if random.random() < self.error_rate:
            self._error_count += 1
            # Flip a random bit
            data = bytearray(message.data)
            if len(data) > 0:
                byte_idx = random.randint(0, len(data) - 1)
                bit_idx = random.randint(0, 7)
                data[byte_idx] ^= (1 << bit_idx)
                message = CANMessage(message.can_id, bytes(data))
        
        # Add to buffer
        can_id = message.can_id
        if can_id not in self._message_buffer:
            self._message_buffer[can_id] = []
        self._message_buffer[can_id].append(message)
        
        return True
    
    def receive(self, can_id: int, timeout_ms: float = 0) -> Optional[CANMessage]:
        """
        Receive a CAN message by ID.
        
        Args:
            can_id: CAN ID to receive.
            timeout_ms: Timeout in milliseconds (0 = no wait).
            
        Returns:
            CANMessage if available, None otherwise.
        """
        if can_id in self._message_buffer and self._message_buffer[can_id]:
            self._rx_count += 1
            return self._message_buffer[can_id].pop(0)
        
        return None
    
    def receive_all(self, can_id: int) -> List[CANMessage]:
        """
        Receive all messages for a CAN ID.
        
        Args:
            can_id: CAN ID to receive.
            
        Returns:
            List of CANMessages.
        """
        if can_id in self._message_buffer:
            messages = self._message_buffer[can_id]
            self._message_buffer[can_id] = []
            self._rx_count += len(messages)
            return messages
        return []
    
    def clear(self) -> None:
        """Clear all buffered messages."""
        self._message_buffer.clear()
    
    def get_stats(self) -> Dict[str, int]:
        """Get transmission statistics."""
        return {
            "tx_count": self._tx_count,
            "rx_count": self._rx_count,
            "lost_count": self._lost_count,
            "error_count": self._error_count
        }
    
    def reset_stats(self) -> None:
        """Reset transmission statistics."""
        self._tx_count = 0
        self._rx_count = 0
        self._lost_count = 0
        self._error_count = 0
