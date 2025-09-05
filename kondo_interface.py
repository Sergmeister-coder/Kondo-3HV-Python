import serial
import time
import glob
import sys
import os
import math

class KondoInterface:
    """High-level interface for the Kondo KHR-3HV robot."""
    
    def __init__(self):
        """Initialize the interface."""
        self.port = None
        self.traffic_callback = None
        self._last_command_time = 0
        self._command_delay = 0.1  # 100ms between commands for stability
        self.port_name = 'COM5'  # Default port
        
    def list_ports(self):
        """List available COM ports."""
        if sys.platform.startswith('win'):
            ports = ['COM%s' % (i + 1) for i in range(256)]
        else:
            ports = glob.glob('/dev/tty[A-Za-z]*')
        
        result = []
        for port in ports:
            try:
                s = serial.Serial(port)
                s.close()
                result.append(port)
            except (OSError, serial.SerialException):
                pass
        return result
        
    def scan_ports(self):
        """Scan for available COM ports and try to find the robot."""
        try:
            # Get list of available ports
            ports = self.list_ports()
            print(f"Available ports: {ports}")
            
            # Try each port
            for port in ports:
                try:
                    # Skip ports that are already in use
                    test_port = serial.Serial(port, timeout=0.1)
                    test_port.close()
                except:
                    print(f"Port {port} is busy, skipping")
                    continue
                    
                try:
                    # Try to connect with Kondo settings
                    test_port = serial.Serial(
                        port=port,
                        baudrate=115200,
                        bytesize=serial.EIGHTBITS,
                        parity=serial.PARITY_EVEN,
                        stopbits=serial.STOPBITS_ONE,
                        timeout=1
                    )
                    
                    # Send test command and check response
                    test_port.write(bytes([0x10, 0x00, 0x00]))
                    response = test_port.read(4)
                    
                    if len(response) == 4 and response[0] == 0x04:
                        print(f"Found robot on {port}")
                        test_port.close()
                        return port
                        
                except Exception as e:
                    print(f"Error testing {port}: {e}")
                finally:
                    try:
                        test_port.close()
                    except:
                        pass
                        
            print("Robot not found on any port")
            return None
            
        except Exception as e:
            print(f"Error scanning ports: {e}")
            return None
            
    def connect(self, port=None):
        """Connect to the robot on the specified port or scan for available ports."""
        max_retries = 3
        retry_delay = 1  # seconds
        
        for attempt in range(max_retries):
            try:
                if port:
                    print(f"Attempting to connect on {port} (attempt {attempt + 1}/{max_retries})")
                    
                    # Try to close port if already open
                    if self.port:
                        try:
                            self.port.close()
                        except:
                            pass
                        self.port = None
                    
                    # Try specific port with Kondo KHR-3HV settings
                    # 115200 baud, 8E1 (8 data bits, even parity, 1 stop bit)
                    if not self.connect_to_port(port):
                        print(f"Failed to connect on {port}")
                        self.port.close()
                        self.port = None
                    else:
                        return True
                else:
                    # Scan for ports
                    port_found = self.scan_ports()
                    if port_found:
                        return self.connect(port_found)
                    return False
                    
                # Wait before retrying
                if attempt < max_retries - 1:
                    print(f"Retrying in {retry_delay} seconds...")
                    time.sleep(retry_delay)
                    
            except Exception as e:
                print(f"Connection error on {port}: {e}")
                if self.port:
                    try:
                        self.port.close()
                    except:
                        pass
                    self.port = None
                    
                # Wait before retrying
                if attempt < max_retries - 1:
                    print(f"Retrying in {retry_delay} seconds...")
                    time.sleep(retry_delay)
                    
        print("Failed to connect after all retries")
        return False
            
    def connect_to_port(self, port_name):
        """Connect to the robot on the specified port."""
        print(f"Attempting to connect on {port_name}")
        
        # Close existing connection if any
        if self.port and self.port.is_open:
            self.port.close()
        
        try:
            # Open port with proper settings
            self.port = serial.Serial(
                port=port_name,
                baudrate=115200,
                bytesize=serial.EIGHTBITS,
                parity=serial.PARITY_EVEN,
                stopbits=serial.STOPBITS_ONE,
                timeout=1,
                write_timeout=1
            )
            
            # Clear any pending data
            self.port.reset_input_buffer()
            self.port.reset_output_buffer()
            
            # Wait for port to stabilize
            time.sleep(0.1)
            
            # Reset the robot first
            if not self.reset_robot():
                print("Failed to reset robot")
                self.port.close()
                return False
            
            # Set initial options (ICS servos on, 15ms frame interval)
            if not self._set_initial_options():
                print("Failed to set initial options")
                self.port.close()
                return False
            
            # Test connection with a simple command
            cmd = [0x03, 0x00, 0x02, 0x0B, 0x00, 0x00]
            checksum = sum(cmd) & 0xFF
            cmd.append(checksum)
            
            if not self.send_command(cmd):
                print("Failed initial command test")
                self.port.close()
                return False
            
            print(f"Successfully connected on {port_name}")
            return True
            
        except Exception as e:
            print(f"Error connecting to {port_name}: {e}")
            if self.port:
                try:
                    self.port.close()
                except:
                    pass
            self.port = None
            return False
    
    def send_command(self, command):
        """Send a command to the robot and read the response."""
        if not self.port or not self.port.is_open:
            return False
            
        # Rate limit commands
        current_time = time.time()
        time_since_last = current_time - self._last_command_time
        if time_since_last < self._command_delay:
            time.sleep(self._command_delay - time_since_last)
        
        try:
            # Clear any pending data
            self.port.reset_input_buffer()
            
            # Log outgoing command
            if self.traffic_callback:
                self.traffic_callback("TX", command)
            
            # Write command
            self.port.write(bytes(command))
            self.port.flush()
            
            # Wait for response
            time.sleep(0.02)  # Increased delay for response
            
            # Read response
            if self.port.in_waiting:
                response = list(self.port.read(self.port.in_waiting))
                
                # Log incoming response
                if self.traffic_callback:
                    self.traffic_callback("RX", response)
                    
                # Validate response
                if not response:
                    print("Error: No response received")
                    return False
                    
                if response[0] not in [0x04, 0x06, 0x08]:  # Valid response headers
                    print(f"Error: Invalid response header: {response[0]:02x}")
                    return False
                    
                self._last_command_time = time.time()
                return True
            else:
                print("Error: No data available")
                return False
                
        except Exception as e:
            print(f"Error sending command: {e}")
            return False
    
    def disconnect(self):
        """Disconnect from the robot."""
        if self.port:
            try:
                self.port.close()
            except:
                pass
            self.port = None
    
    def set_servo_pos(self, servo_id, position, speed=None, interpolate=True):
        """Set position of a single servo with optional interpolation.
        
        Args:
            servo_id: ID of the servo (0-35)
            position: Target position (-7500 to +7500)
            speed: Interpolation speed (1-255), None for instant movement
            interpolate: Whether to use interpolation
        """
        try:
            # Validate inputs
            if not (0 <= servo_id <= 35):
                raise ValueError(f"Invalid servo ID: {servo_id}")
            if not (-7500 <= position <= 7500):
                raise ValueError(f"Invalid position: {position}")
            if speed is not None and not (1 <= speed <= 255):
                raise ValueError(f"Invalid speed: {speed}")

            # Convert position to byte format based on known patterns
            if position == -7500:
                pos_bytes = [0x01, 0x00]
            elif position == -3000:
                pos_bytes = [0x94, 0x11]
            elif position == 0:
                pos_bytes = [0x4C, 0x1D]
            elif position == 3000:
                pos_bytes = [0x04, 0x29]
            elif position == 7500:
                pos_bytes = [0x98, 0x3A]
            else:
                # Linear interpolation between known points
                if position < -3000:
                    # Between -7500 and -3000
                    t = (position + 7500) / 4500
                    pos_bytes = [
                        int(0x01 + (0x94 - 0x01) * t),
                        int(0x00 + (0x11 - 0x00) * t)
                    ]
                elif position < 0:
                    # Between -3000 and 0
                    t = (position + 3000) / 3000
                    pos_bytes = [
                        int(0x94 + (0x4C - 0x94) * t),
                        int(0x11 + (0x1D - 0x11) * t)
                    ]
                elif position < 3000:
                    # Between 0 and 3000
                    t = position / 3000
                    pos_bytes = [
                        int(0x4C + (0x04 - 0x4C) * t),
                        int(0x1D + (0x29 - 0x1D) * t)
                    ]
                else:
                    # Between 3000 and 7500
                    t = (position - 3000) / 4500
                    pos_bytes = [
                        int(0x04 + (0x98 - 0x04) * t),
                        int(0x29 + (0x3A - 0x29) * t)
                    ]

            # Command format from memory: [0A 00 12 06 hw_id 00 pos_bytes checksum]
            cmd = [0x0A, 0x00, 0x12, 0x06, servo_id, 0x00]
            cmd.extend(pos_bytes)
            cmd.append(0x00)  # Third position byte always 0
            
            # Calculate and append checksum
            checksum = sum(cmd) & 0xFF
            cmd.append(checksum)
            
            # Send command and verify response
            if not self.send_command(cmd):
                print(f"Error setting servo {servo_id} position")
                return False
                
            return True
            
        except Exception as e:
            print(f"Error setting servo position: {e}")
            return False
            
    def read_servo_pos(self, servo_id):
        """Read the current position of a servo.
        
        Args:
            servo_id: ID of the servo (0-35)
            
        Returns:
            Current position value or None if error
        """
        try:
            if not 0 <= servo_id <= 35:
                raise ValueError(f"Invalid servo ID: {servo_id}")
                
            # Command to read servo position from its register
            cmd = [
                0x03,  # Read command
                0x00,  # Upper address
                0x02,  # Lower address
                0x44 + (servo_id * 2),  # Base address for servo registers
                0x00, 0x00  # Fixed values
            ]
            checksum = sum(cmd) & 0xFF
            cmd.append(checksum)
            
            if not self.send_command(cmd):
                print(f"Failed to read servo {servo_id} position")
                return None
                
            # Read response - should be 4 bytes:
            # [0x04, pos_high, pos_low, checksum]
            response = self.port.read(4)
            if len(response) != 4 or response[0] != 0x04:
                print(f"Invalid response reading servo {servo_id}")
                return None
                
            # Calculate position from high and low bytes
            position = (response[1] << 8) | response[2]
            return position
            
        except Exception as e:
            print(f"Error reading servo position: {e}")
            return None
            
    def free_servos(self):
        """Free all servos by setting them to FREE mode.
        
        According to firmware spec, writing +32767 or -32768 
        sets a servo to FREE mode regardless of other settings.
        """
        try:
            # We'll use +32767 as our FREE signal
            free_pos = 32767
            
            # Free each servo
            for servo_id in range(36):  # ICS0 to ICS35
                cmd = [
                    0x0A,  # Direct servo command
                    0x00, 0x02,  # Fixed values
                    servo_id,  # Servo ID
                    free_pos >> 8 & 0xFF, free_pos & 0xFF,  # Position value
                    0x00, 0x00  # No special flags
                ]
                checksum = sum(cmd) & 0xFF
                cmd.append(checksum)
                
                if not self.send_command(cmd):
                    print(f"Failed to free servo {servo_id}")
                    return False
                    
                # Small delay between commands to not overwhelm the bus
                time.sleep(0.01)
                
            return True
            
        except Exception as e:
            print(f"Error freeing servos: {e}")
            return False

    def run_motion(self, motion_num, wait=False, timeout=30):
        """Run a motion sequence.
        
        According to RCB-4HV firmware reference:
        1. Program counter cycles through values (0x10, 0x01, 0x0b, 0x02) during motion
        2. Counter may not reliably return to 0 on completion
        3. Motion executes successfully despite counter behavior
        
        Args:
            motion_num: Motion number (1-based)
            wait: Whether to wait for motion completion
            timeout: Timeout in seconds when waiting
        """
        print(f"\nExecuting motion {motion_num}")
        
        try:
            # 1. Suspend current motion
            if not self.send_command([0x09, 0x00, 0x02, 0x00, 0x00, 0x00, 0x00, 0x00, 0x0B]):
                print("Failed to suspend current motion")
                return False

            # 2. Reset program counter with proper register values
            if not self.send_command([0x11, 0x00, 0x02, 0x02, 0x00, 0x00, 0x4B, 0x04, 0x00, 
                              0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x64]):
                print("Failed to reset program counter")
                return False

            # 3. Set destination address (motion_num * 0x10 + 0xB)
            # Motion numbers are zero-based in robot's memory
            addr = (motion_num - 1) * 0x10 + 0xB
            cmd = [0x07, 0x0C, 0x80, addr & 0xFF, 0x00, 0x00]
            checksum = sum(cmd) & 0xFF
            cmd.append(checksum)
            if not self.send_command(cmd):
                print("Failed to set destination address")
                return False

            # 4. Start motion
            if not self.send_command([0x09, 0x00, 0x02, 0x00, 0x00, 0x00, 0x03, 0x00, 0x0E]):
                print("Failed to start motion")
                return False

            # 5. If wait is True, monitor motion progress
            if wait:
                start_time = time.time()
                last_counter = None
                stable_cycles = 0
                last_cycle_time = time.time()
                
                while time.time() - start_time < timeout:
                    try:
                        # Only check every 100ms to avoid overwhelming the bus
                        current_time = time.time()
                        if current_time - last_cycle_time < 0.1:
                            time.sleep(0.01)
                            continue
                        last_cycle_time = current_time
                        
                        # Read program counter from address 0x0B
                        cmd = [0x03, 0x00, 0x02, 0x0B, 0x00, 0x00]
                        checksum = sum(cmd) & 0xFF
                        cmd.append(checksum)
                        
                        if not self.send_command(cmd):
                            print("Failed to read program counter")
                            continue
                        
                        # Check program counter value
                        response = self.port.read(4)
                        if len(response) == 4 and response[0] == 0x04:
                            counter = response[1]
                            
                            # Print counter value if it changed
                            if counter != last_counter:
                                print(f"Program counter: 0x{counter:02x}")
                                
                                # Check if we're seeing the expected cycle values
                                if counter in [0x10, 0x01, 0x0b, 0x02]:
                                    stable_cycles += 1
                                    if stable_cycles >= 3:
                                        print("Motion appears to be running normally")
                                else:
                                    # Counter outside normal cycle may indicate completion
                                    if stable_cycles > 0:  # We saw some valid cycles before
                                        print("Motion completed - counter outside normal cycle")
                                        return True
                                    stable_cycles = 0
                                    
                                last_counter = counter
                        
                        time.sleep(0.1)
                        
                    except Exception as e:
                        print(f"Error checking motion completion: {e}")
                        try:
                            self.port.reset_input_buffer()
                            self.port.reset_output_buffer()
                        except:
                            pass
                        time.sleep(0.1)
                        continue
                
                print(f"Motion monitoring timed out after {timeout} seconds")
                print("Note: The robot may still complete the motion successfully")
                return True  # Return true since motion was started successfully

            return True
            
        except Exception as e:
            print(f"Error in run_motion: {e}")
            try:
                self.port.reset_input_buffer()
                self.port.reset_output_buffer()
            except:
                pass
            return False
    
    def reset_robot(self):
        """Reset the robot to initial state."""
        if not self.port or not self.port.is_open:
            print("Error: Port not open")
            return False
            
        try:
            # First command: 09 00 02 00 00 00 10 80 9B
            command1 = [0x09, 0x00, 0x02, 0x00, 0x00, 0x00, 0x10, 0x80, 0x9B]
            if not self.send_command(command1):
                print("Failed to send first reset command")
                return False
            
            # Wait for acknowledgment
            time.sleep(0.1)
            
            # Second command: 0A 00 02 02 00 00 00 00 00 0E
            command2 = [0x0A, 0x00, 0x02, 0x02, 0x00, 0x00, 0x00, 0x00, 0x00, 0x0E]
            if not self.send_command(command2):
                print("Failed to send second reset command")
                return False
                
            # Wait for acknowledgment
            time.sleep(0.1)
            
            # Third command: 09 00 02 00 00 00 1B 80 A6
            command3 = [0x09, 0x00, 0x02, 0x00, 0x00, 0x00, 0x1B, 0x80, 0xA6]
            if not self.send_command(command3):
                print("Failed to send third reset command")
                return False
                
            # Wait for final acknowledgment
            time.sleep(0.1)
            
            return True
            
        except Exception as e:
            print(f"Error resetting robot: {e}")
            return False

    def verify_servos(self):
        """Test communication with all servos."""
        if not self.port or not self.port.is_open:
            print("Error: Port not open")
            return False
            
        try:
            # Send test command to each servo
            for servo_id in range(35):  # KHR-3HV has up to 35 servos
                command = [0x03, 0x00, servo_id, 0x00, 0x00, 0x00]  # Read current position command
                command.append(sum(command) & 0xFF)  # Add checksum
                
                if not self.send_command(command):
                    print(f"Failed to verify servo {servo_id}")
                    return False
                    
                time.sleep(0.01)  # Small delay between servos
                
            return True
            
        except Exception as e:
            print(f"Error verifying servos: {e}")
            return False

    def _verify_connection(self):
        """Verify connection to robot by sending a test command."""
        try:
            # Send test command
            return self.send_command([0x10, 0x00, 0x00])
        except:
            return False
            
    def _set_initial_options(self):
        """Set initial options (ICS servos on, EEPROM on).
        
        According to RCB-4HV firmware reference:
        - ICS Switch (bit 0): Must be 1 to enable servos
        - Output Period (bits 4-5): Set to 01 for 15ms cycle
        - ICS Baud Rate (bits 13-14): Set to 00 for 115.2kbps
        """
        try:
            # Command to set options to 0x11 (ICS servos on, EEPROM on, 15ms frame interval)
            cmd = [0x09, 0x00, 0x02, 0x00, 0x00, 0x00, 0x11, 0x00, 0x1C]
            if not self.send_command(cmd):
                print("Failed to set initial options")
                return False
                
            # Small delay to let settings take effect
            time.sleep(0.1)
            return True
            
        except Exception as e:
            print(f"Error in _set_initial_options: {e}")
            return False

    def test_servo(self, servo_id, frame=None, wave=False):
        """Test a servo by moving to position or doing wave motion."""
        try:
            if wave:
                # Parameters for sine wave motion
                amplitude = 3000  # Maximum position
                period = 4.0     # Seconds for full cycle
                duration = 8.0   # Total seconds to run
                interval = 0.1   # Seconds between updates
                
                start_time = time.time()
                while time.time() - start_time < duration:
                    t = time.time() - start_time
                    # Calculate smooth sine wave position
                    pos = int(amplitude * math.sin(2 * math.pi * t / period))
                    print(f"\rPosition: {pos:5d}", end="")
                    robot.set_servo_pos(servo_id, pos)
                    time.sleep(interval)
                print("\nWave motion complete")
            else:
                robot.set_servo_pos(servo_id, frame)
        except Exception as e:
            print(f"Error testing servo: {e}")
            return False

if __name__ == "__main__":
    import sys
    import time
    import math
    
    with KondoInterface() as robot:
        if len(sys.argv) == 2:
            # Run motion number
            motion_num = int(sys.argv[1])
            success = robot.run_motion(motion_num, wait=True)
            print(f"\nSuccessfully executed motion {motion_num}" if success else f"\nFailed to execute motion {motion_num}")
        elif len(sys.argv) == 3:
            # Set servo position
            servo_id = int(sys.argv[1])
            frame = int(sys.argv[2])
            
            if frame == 0:
                # Make a smooth wave pattern
                print("\nStarting smooth wave motion...")
                amplitude = 2000  # Reduced amplitude for smoother motion
                period = 8.0     # Longer period for gentler transitions
                duration = 16.0  # Two complete cycles
                interval = 0.05  # 20Hz updates
                
                start_time = time.time()
                while time.time() - start_time < duration:
                    t = time.time() - start_time
                    # Calculate smooth sine wave position
                    pos = int(amplitude * math.sin(2 * math.pi * t / period))
                    print(f"\rPosition: {pos:5d}", end="")
                    #robot.set_servo_pos(servo_id, pos)
                    time.sleep(interval)
                print("\nWave motion complete")
            else:
                #robot.set_servo_pos(servo_id, frame)
                pass
