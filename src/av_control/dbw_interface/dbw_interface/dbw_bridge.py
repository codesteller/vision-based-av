#!/usr/bin/env python3
"""
DBW Bridge
Handles communication between ROS2 and DBW ECU
"""

import struct
from typing import Optional, Tuple, Dict, Any
from dataclasses import dataclass
from enum import IntEnum


class DBWMessageID(IntEnum):
    """CAN Message IDs for DBW communication"""
    # Commands (to ECU)
    SYSTEM_CMD = 0x100
    STEERING_CMD = 0x101
    THROTTLE_CMD = 0x102
    BRAKE_CMD = 0x103
    DIO_CMD = 0x104
    CALIBRATION_CMD = 0x105
    
    # Feedback (from ECU)
    SYSTEM_FB = 0x200
    STEERING_FB = 0x201
    THROTTLE_FB = 0x202
    BRAKE_FB = 0x203
    VEHICLE_FB = 0x204
    BATTERY_FB = 0x205
    CALIBRATION_FB = 0x206


@dataclass
class SteeringState:
    """Steering actuator state"""
    position: float = 0.0  # normalized [-1, 1]
    velocity: float = 0.0
    torque: float = 0.0
    enabled: bool = False
    fault: bool = False


@dataclass
class ThrottleState:
    """Throttle actuator state"""
    position: float = 0.0  # normalized [0, 1]
    enabled: bool = False
    fault: bool = False


@dataclass
class BrakeState:
    """Brake actuator state"""
    position: float = 0.0  # normalized [0, 1]
    pressure: float = 0.0
    enabled: bool = False
    fault: bool = False


@dataclass
class VehicleState:
    """Vehicle state from ECU"""
    speed: float = 0.0  # m/s
    rpm: float = 0.0
    fuel_level: float = 0.0
    gear: int = 0  # 0=Park, 1=Reverse, 2=Neutral, 3=Drive
    faults: int = 0


class DBWBridge:
    """
    Bridge class for DBW ECU communication
    
    Handles message encoding/decoding for CAN or serial communication
    with the Drive-by-Wire ECU.
    """
    
    def __init__(self, interface: str = 'can0'):
        """
        Initialize DBW bridge
        
        Args:
            interface: CAN interface name or serial port
        """
        self.interface = interface
        self.connected = False
        
        # State
        self.steering_state = SteeringState()
        self.throttle_state = ThrottleState()
        self.brake_state = BrakeState()
        self.vehicle_state = VehicleState()
        
        # Safety limits
        self.max_steering_rate = 0.5  # rad/s
        self.max_throttle_rate = 2.0  # 1/s
        self.max_brake_rate = 5.0  # 1/s
        
        # Last commanded values for rate limiting
        self.last_steering_cmd = 0.0
        self.last_throttle_cmd = 0.0
        self.last_brake_cmd = 0.0
    
    def connect(self) -> bool:
        """
        Connect to DBW ECU
        
        Returns:
            True if connected successfully
        """
        try:
            # TODO: Implement actual CAN/serial connection
            # For CAN: use python-can library
            # For serial: use pyserial
            self.connected = True
            return True
        except Exception as e:
            print(f"Failed to connect to DBW ECU: {e}")
            self.connected = False
            return False
    
    def disconnect(self) -> None:
        """Disconnect from DBW ECU"""
        self.connected = False
    
    def encode_steering_command(
        self,
        position: float,
        intensity: float,
        enable: bool
    ) -> bytes:
        """
        Encode steering command for transmission
        
        Args:
            position: Steering position [-1, 1]
            intensity: Control intensity [0, 1]
            enable: Enable flag
            
        Returns:
            Encoded bytes
        """
        # Clamp values
        position = max(-1.0, min(1.0, position))
        intensity = max(0.0, min(1.0, intensity))
        
        # Rate limit
        position = self._rate_limit(
            position, self.last_steering_cmd, self.max_steering_rate
        )
        self.last_steering_cmd = position
        
        # Convert to CAN frame format
        # Format: [position_h, position_l, intensity, enable, reserved...]
        pos_int = int((position + 1.0) * 32767.5)  # 0-65535
        intensity_int = int(intensity * 255)
        enable_byte = 1 if enable else 0
        
        return struct.pack(
            '>HBBxxxx',  # Big-endian: uint16, uint8, uint8, 4 reserved
            pos_int, intensity_int, enable_byte
        )
    
    def encode_throttle_command(
        self,
        position: float,
        intensity: float,
        enable: bool
    ) -> bytes:
        """Encode throttle command"""
        position = max(0.0, min(1.0, position))
        intensity = max(0.0, min(1.0, intensity))
        
        position = self._rate_limit(
            position, self.last_throttle_cmd, self.max_throttle_rate
        )
        self.last_throttle_cmd = position
        
        pos_int = int(position * 65535)
        intensity_int = int(intensity * 255)
        enable_byte = 1 if enable else 0
        
        return struct.pack('>HBBxxxx', pos_int, intensity_int, enable_byte)
    
    def encode_brake_command(
        self,
        position: float,
        intensity: float,
        enable: bool
    ) -> bytes:
        """Encode brake command"""
        position = max(0.0, min(1.0, position))
        intensity = max(0.0, min(1.0, intensity))
        
        position = self._rate_limit(
            position, self.last_brake_cmd, self.max_brake_rate
        )
        self.last_brake_cmd = position
        
        pos_int = int(position * 65535)
        intensity_int = int(intensity * 255)
        enable_byte = 1 if enable else 0
        
        return struct.pack('>HBBxxxx', pos_int, intensity_int, enable_byte)
    
    def encode_dio_command(
        self,
        headlight: bool,
        taillight: bool,
        left_indicator: bool,
        right_indicator: bool,
        horn: bool,
        hazard: bool
    ) -> bytes:
        """Encode digital I/O command"""
        flags = (
            (1 if headlight else 0) |
            (2 if taillight else 0) |
            (4 if left_indicator else 0) |
            (8 if right_indicator else 0) |
            (16 if horn else 0) |
            (32 if hazard else 0)
        )
        
        return struct.pack('>Bxxxxxxx', flags)
    
    def decode_steering_feedback(self, data: bytes) -> SteeringState:
        """Decode steering feedback"""
        if len(data) < 8:
            return self.steering_state
        
        pos_int, vel_int, torque_int, status = struct.unpack('>HHHBx', data)
        
        self.steering_state.position = (pos_int / 32767.5) - 1.0
        self.steering_state.velocity = (vel_int / 32767.5 - 1.0) * 10.0
        self.steering_state.torque = (torque_int / 32767.5 - 1.0) * 100.0
        self.steering_state.enabled = bool(status & 0x01)
        self.steering_state.fault = bool(status & 0x80)
        
        return self.steering_state
    
    def decode_vehicle_feedback(self, data: bytes) -> VehicleState:
        """Decode vehicle feedback"""
        if len(data) < 8:
            return self.vehicle_state
        
        speed_int, rpm_int, fuel_int, gear, faults = struct.unpack('>HHBBxB', data)
        
        self.vehicle_state.speed = speed_int / 100.0  # cm/s to m/s
        self.vehicle_state.rpm = rpm_int
        self.vehicle_state.fuel_level = fuel_int / 255.0
        self.vehicle_state.gear = gear
        self.vehicle_state.faults = faults
        
        return self.vehicle_state
    
    def _rate_limit(self, target: float, current: float, max_rate: float, dt: float = 0.02) -> float:
        """Apply rate limiting to command"""
        max_change = max_rate * dt
        change = target - current
        
        if abs(change) > max_change:
            return current + (max_change if change > 0 else -max_change)
        
        return target
    
    def emergency_stop(self) -> Dict[str, bytes]:
        """
        Generate emergency stop commands
        
        Returns:
            Dictionary of encoded commands
        """
        return {
            'throttle': self.encode_throttle_command(0.0, 1.0, True),
            'brake': self.encode_brake_command(1.0, 1.0, True),
            'steering': self.encode_steering_command(0.0, 0.0, False),
        }
    
    def is_healthy(self) -> bool:
        """Check if DBW system is healthy"""
        return (
            self.connected and
            not self.steering_state.fault and
            not self.throttle_state.fault and
            not self.brake_state.fault and
            self.vehicle_state.faults == 0
        )
