#!/usr/bin/env python3
"""
CAN Protocol Handler for DBW Communication
"""

import struct
from typing import Optional, Tuple, Callable, Dict
from dataclasses import dataclass
from enum import IntEnum


class CANProtocol:
    """
    CAN Protocol handler for DBW ECU
    
    Handles frame encoding/decoding and communication
    with the vehicle's CAN bus.
    """
    
    def __init__(self, channel: str = 'can0', bitrate: int = 500000):
        """
        Initialize CAN protocol
        
        Args:
            channel: CAN channel name
            bitrate: CAN bus bitrate
        """
        self.channel = channel
        self.bitrate = bitrate
        self.bus = None
        self.connected = False
        
        # Message handlers
        self.handlers: Dict[int, Callable] = {}
    
    def connect(self) -> bool:
        """
        Connect to CAN bus
        
        Returns:
            True if connected
        """
        try:
            # Note: Requires python-can library
            # pip install python-can
            import can
            
            self.bus = can.interface.Bus(
                channel=self.channel,
                interface='socketcan',
                bitrate=self.bitrate
            )
            self.connected = True
            return True
            
        except ImportError:
            print("python-can library not installed")
            return False
        except Exception as e:
            print(f"Failed to connect to CAN bus: {e}")
            return False
    
    def disconnect(self) -> None:
        """Disconnect from CAN bus"""
        if self.bus:
            self.bus.shutdown()
        self.connected = False
    
    def send(self, can_id: int, data: bytes) -> bool:
        """
        Send CAN message
        
        Args:
            can_id: CAN arbitration ID
            data: Message data (up to 8 bytes)
            
        Returns:
            True if sent successfully
        """
        if not self.connected or self.bus is None:
            return False
        
        try:
            import can
            
            msg = can.Message(
                arbitration_id=can_id,
                data=data,
                is_extended_id=False
            )
            self.bus.send(msg)
            return True
            
        except Exception as e:
            print(f"Failed to send CAN message: {e}")
            return False
    
    def receive(self, timeout: float = 0.01) -> Optional[Tuple[int, bytes]]:
        """
        Receive CAN message
        
        Args:
            timeout: Receive timeout in seconds
            
        Returns:
            (can_id, data) tuple or None
        """
        if not self.connected or self.bus is None:
            return None
        
        try:
            msg = self.bus.recv(timeout=timeout)
            if msg:
                return (msg.arbitration_id, bytes(msg.data))
            return None
            
        except Exception:
            return None
    
    def register_handler(self, can_id: int, handler: Callable) -> None:
        """
        Register message handler
        
        Args:
            can_id: CAN ID to handle
            handler: Callback function(data: bytes)
        """
        self.handlers[can_id] = handler
    
    def process_messages(self, timeout: float = 0.001) -> int:
        """
        Process incoming messages
        
        Args:
            timeout: Receive timeout
            
        Returns:
            Number of messages processed
        """
        count = 0
        
        while True:
            result = self.receive(timeout)
            if result is None:
                break
            
            can_id, data = result
            
            if can_id in self.handlers:
                self.handlers[can_id](data)
            
            count += 1
        
        return count


class MockCANBus:
    """
    Mock CAN bus for testing without hardware
    """
    
    def __init__(self):
        self.messages = []
        self.connected = True
    
    def send(self, can_id: int, data: bytes) -> bool:
        """Store sent message"""
        self.messages.append((can_id, data))
        return True
    
    def receive(self, timeout: float = 0.01) -> Optional[Tuple[int, bytes]]:
        """Return mock feedback message"""
        # Generate mock vehicle feedback
        import time
        import struct
        
        # Simulate vehicle state
        speed = int(500)  # 5 m/s in cm/s
        rpm = 1500
        fuel = 200
        gear = 3  # Drive
        faults = 0
        
        data = struct.pack('>HHBBxB', speed, rpm, fuel, gear, faults)
        
        return (0x204, data)  # VEHICLE_FB
    
    def disconnect(self) -> None:
        self.connected = False
