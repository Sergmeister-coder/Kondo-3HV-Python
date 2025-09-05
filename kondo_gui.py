import sys
import time
import tkinter as tk
from tkinter import ttk
from kondo_interface import KondoInterface
import queue
import threading

class ServoControl(ttk.Frame):
    def __init__(self, parent, servo_id, name="", callback=None):
        super().__init__(parent)
        self.servo_id = servo_id
        self.callback = callback
        self._last_update = 0
        self._update_delay = 0.2  # Increased to 200ms between updates
        self._cached_position = 0
        self._update_pending = False
        self._updating = False
        self._last_sent_position = 0
        self._position_threshold = 100  # Only send updates for changes > 100 units
        
        self.grid_columnconfigure(1, weight=1)
        
        if name:
            label_text = f"Servo {servo_id} - {name}"
        else:
            label_text = f"Servo {servo_id}"
        label = ttk.Label(self, text=label_text, width=30, anchor="w")
        label.grid(row=0, column=0, padx=5, sticky="w")
        
        self.slider = ttk.Scale(self, from_=-7500, to=7500, orient=tk.HORIZONTAL,
                              command=self.on_slider_change)
        self.slider.grid(row=0, column=1, padx=5, sticky="ew")
        
        self.position = tk.StringVar(value="0")
        self.position.trace_add("write", self.on_spinbox_change)
        self.spinbox = ttk.Spinbox(self, from_=-7500, to=7500, width=8,
                                 textvariable=self.position)
        self.spinbox.grid(row=0, column=2, padx=2)
        
        self.pos_label = ttk.Label(self, text="0", width=6)
        self.pos_label.grid(row=0, column=3, padx=2)
    
    def update_position(self, value, skip_callback=False):
        """Update widget position without triggering callbacks"""
        if self._updating:
            return
            
        try:
            self._updating = True
            self._cached_position = value
            self.slider.set(value)
            self.position.set(str(value))
            self.pos_label.config(text=str(value))
            
            # Only send updates if position changed significantly
            if not skip_callback and self.callback:
                if abs(value - self._last_sent_position) > self._position_threshold:
                    self.callback(self.servo_id, value)
                    self._last_sent_position = value
        finally:
            self._updating = False
    
    def on_slider_change(self, value):
        if self._updating:
            return
            
        current_time = time.time()
        if current_time - self._last_update < self._update_delay:
            if not self._update_pending:
                self._update_pending = True
                self.after(int(self._update_delay * 1000), self._process_pending_update)
            return
            
        try:
            value = int(float(value))
            self.update_position(value)
            self._last_update = current_time
            self._update_pending = False
        except ValueError:
            pass
    
    def _process_pending_update(self):
        """Process any pending position updates"""
        if self._update_pending:
            try:
                value = int(float(self.slider.get()))
                self.update_position(value)
                self._last_update = time.time()
            except ValueError:
                pass
            finally:
                self._update_pending = False
    
    def on_spinbox_change(self, *args):
        if self._updating:
            return
            
        try:
            value = int(self.position.get())
            value = max(-7500, min(7500, value))
            self.update_position(value)
        except ValueError:
            pass

class TrafficMonitor(tk.Text):
    def __init__(self, parent):
        super().__init__(parent, wrap=tk.NONE, height=10)
        self.configure(font=("Courier", 10))
        
        self.vscroll = ttk.Scrollbar(parent, orient=tk.VERTICAL, command=self.yview)
        self.hscroll = ttk.Scrollbar(parent, orient=tk.HORIZONTAL, command=self.xview)
        self.configure(yscrollcommand=self.vscroll.set, xscrollcommand=self.hscroll.set)
        
        self.vscroll.pack(side=tk.RIGHT, fill=tk.Y)
        self.hscroll.pack(side=tk.BOTTOM, fill=tk.X)
        self.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        
        self.configure(state=tk.DISABLED)
        self.msg_queue = queue.Queue()
        self._buffer = []
        self._last_update = 0
        self._update_interval = 0.1  # Update every 100ms
        self._max_lines = 1000
        self._start_message_processor()
        
    def _start_message_processor(self):
        def process_messages():
            while True:
                try:
                    current_time = time.time()
                    if current_time - self._last_update >= self._update_interval and self._buffer:
                        self.configure(state=tk.NORMAL)
                        
                        # Add buffered messages
                        for timestamp, direction, data in self._buffer:
                            hex_data = " ".join([f"{b:02x}" for b in data])
                            self.insert(tk.END, f"[{timestamp}] {direction}: {hex_data}\n")
                        
                        # Trim old messages if needed
                        if int(self.index('end-1c').split('.')[0]) > self._max_lines:
                            self.delete('1.0', f'end-{self._max_lines}c linestart')
                        
                        self.see(tk.END)
                        self.configure(state=tk.DISABLED)
                        self._buffer.clear()
                        self._last_update = current_time
                    
                    # Get new messages
                    try:
                        while True:
                            msg = self.msg_queue.get_nowait()
                            self._buffer.append(msg)
                    except queue.Empty:
                        pass
                    
                    time.sleep(0.01)
                except Exception as e:
                    print(f"Error processing traffic messages: {e}")
                    
        thread = threading.Thread(target=process_messages, daemon=True)
        thread.start()
    
    def log_traffic(self, direction, data):
        timestamp = time.strftime("%H:%M:%S", time.localtime())
        self.msg_queue.put((timestamp, direction, data))

class KondoGUI(tk.Tk):
    def __init__(self):
        super().__init__()
        
        self.robot = KondoInterface()
        self.robot.traffic_callback = self.on_traffic
        self.monitoring = False
        self.command_queue = queue.Queue()
        self._last_connection_check = 0
        self._connection_check_interval = 5.0  # Reduced frequency: check every 5 seconds
        self._command_threads = []  # Keep track of running threads
        
        self.wii_controller = None
        self.wii_active = False
        
        self.title("Kondo Robot Control")
        self.geometry("1200x800")
        
        # Create main container
        self.main_container = ttk.Frame(self)
        self.main_container.pack(fill=tk.BOTH, expand=True, padx=5, pady=5)
        
        # Status bar
        self.status_bar = ttk.Frame(self.main_container)
        self.status_bar.pack(fill=tk.X, pady=(0, 5))
        
        self.connection_status = ttk.Label(self.status_bar, text="Not Connected", foreground="red")
        self.connection_status.pack(side=tk.LEFT, padx=5)
        
        self.command_status = ttk.Label(self.status_bar, text="Idle")
        self.command_status.pack(side=tk.LEFT, padx=5)
        
        # Main paned window
        paned = ttk.PanedWindow(self.main_container, orient=tk.HORIZONTAL)
        paned.pack(fill=tk.BOTH, expand=True)
        
        # Left pane for controls
        left_frame = ttk.Frame(paned)
        paned.add(left_frame, weight=2)
        
        notebook = ttk.Notebook(left_frame)
        notebook.pack(fill=tk.BOTH, expand=True, pady=5)
        
        # Servo control tab
        servo_tab = ttk.Frame(notebook)
        notebook.add(servo_tab, text="Servo Control")
        
        canvas = tk.Canvas(servo_tab)
        scrollbar = ttk.Scrollbar(servo_tab, orient=tk.VERTICAL, command=canvas.yview)
        scrollable_frame = ttk.Frame(canvas)
        
        scrollable_frame.bind(
            "<Configure>",
            lambda e: canvas.configure(scrollregion=canvas.bbox("all"))
        )
        
        canvas_window = canvas.create_window((0, 0), window=scrollable_frame, anchor="nw")
        canvas.bind('<Configure>', lambda e: canvas.itemconfig(canvas_window, width=e.width))
        canvas.configure(yscrollcommand=scrollbar.set)
        
        # Pack canvas and scrollbar
        scrollbar.pack(side=tk.RIGHT, fill=tk.Y)
        canvas.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        
        # Initialize servo controls
        self.servo_widgets = {}
        self.servo_names = {
            0: "Head Yaw",
            1: "Left Shoulder Pitch",
            2: "Left Shoulder Roll",
            4: "Left Elbow",
            6: "Left Hip Roll",
            7: "Left Hip Pitch",
            8: "Left Knee",
            9: "Left Ankle Pitch",
            10: "Left Ankle Roll",
            11: "Left Ext 1",
            12: "Left Ext 2", 
            13: "Left Ext 3",
            14: "Left Ext 4",
            15: "Left Ext 5",
            16: "Left Ext 6",
            17: "Left Ext 7",
            18: "Waist Yaw",
            19: "Right Shoulder Pitch",
            20: "Right Shoulder Roll",
            23: "Right Elbow",
            24: "Right Hip Pitch",
            25: "Right Hip Roll",
            26: "Right Knee",
            27: "Right Ankle Pitch",
            28: "Right Ankle Roll",
            29: "Right Ext 1",
            30: "Right Ext 2",
            31: "Right Ext 3",
            32: "Right Ext 4",
            33: "Right Ext 5"
        }
        
        # Create servo widgets in batches for better performance
        batch_size = 5
        servo_ids = sorted(self.servo_names.items())
        for i in range(0, len(servo_ids), batch_size):
            batch = servo_ids[i:i+batch_size]
            for servo_id, name in batch:
                servo = ServoControl(scrollable_frame, servo_id, name, self.on_servo_change)
                servo.pack(fill=tk.X, pady=2)
                self.servo_widgets[servo_id] = servo
            self.update_idletasks()  # Update GUI after each batch
            
        # Add a separator
        ttk.Separator(scrollable_frame, orient='horizontal').pack(fill=tk.X, pady=10)
            
        # Add remaining servos in batches
        remaining_servos = [i for i in range(35) if i not in self.servo_names]
        for i in range(0, len(remaining_servos), batch_size):
            batch = remaining_servos[i:i+batch_size]
            for servo_id in batch:
                servo = ServoControl(scrollable_frame, servo_id, "", self.on_servo_change)
                servo.pack(fill=tk.X, pady=2)
                self.servo_widgets[servo_id] = servo
            self.update_idletasks()  # Update GUI after each batch
        
        # Motion control tab
        motion_tab = ttk.Frame(notebook)
        notebook.add(motion_tab, text="Motion Control")
        
        # Motion list frame
        motion_list_frame = ttk.LabelFrame(motion_tab, text="Available Motions")
        motion_list_frame.pack(fill=tk.BOTH, expand=True, padx=5, pady=5)
        
        # Motion list with description
        self.motion_list = ttk.Treeview(motion_list_frame, columns=("Number", "Description"), show="headings")
        self.motion_list.heading("Number", text="Number")
        self.motion_list.heading("Description", text="Description")
        self.motion_list.pack(fill=tk.BOTH, expand=True, padx=5, pady=5)
        
        # Add some predefined motions
        motions = {
            1: "M001 22D001_Greeting (22DOF)A",
            2: "M002 22D002_Home position (22DOF)",
            3: "M003 22D003_Wave",
            4: "M004 22D004_Hey hey hey!",
            5: "M005 22D005_Sea sway",
            6: "M006 22D006_Handstand (22DOF)A",
            7: "M007 M007",
            8: "M008 22D008_Applause (M40 call, counter 10 times)",
            9: "M009 22D009_3-3-7 beat (M40 call)",
            10: "M010 22D010_Push-ups (counter 10 times)",
            11: "M011 22D011_One-legged flexion (counter 5 times)",
            12: "M012 22D012_ Bunny hop (counter 3 times)",
            13: "M013 22D013_ Get up (direction judgment, RAS-3 compatible)",
            14: "M014 22D014_ Get up (prone)",
            15: "M015 22D015_ Get up (back)",
            16: "M016 22D016_ Micro walk (forward counter 5 steps)",
            17: "M017 22D017_ Micro walk (backward counter 5 steps)",
            18: "M018 22D018_ Micro walk (left side counter 5 steps)",
            19: "M019 22D019_ Micro walk (right side counter 5 steps)",
            20: "M020 22D020_ Standard turn (left counter 5 times)",
            21: "M021 22D021_ Standard turn (right counter 5 times)",
            22: "M022 22D022_Standard walking B (forward_counter 5 steps)",
            23: "M023 22D023_Standard walking B (back_counter 5 steps)",
            24: "M024 22D024_Standard walking (left side counter 5 steps)",
            25: "M025 22D025_Standard walking (right side counter 5 steps)",
            26: "M026 22D026_Kick the ball forward (left leg)",
            27: "M027 22D027_Kick the ball forward (right leg)",
            28: "M028 22D028_Kick the ball sideways (left leg)",
            29: "M029 22D029_Kick the ball sideways (right leg)",
            30: "M030 22D030_Kick the ball backwards (left leg)",
            31: "M031 22D031_Kick the ball backwards (right leg)",
            32: "M032 M032",
            33: "M033 22D033_Crouch (Defense_22DOF)A",
            34: "M034 22D034_Forward Punch (22DOF)A",
            35: "M035 22D035_Cross Fist (Left_22DOF)A",
            36: "M036 22D036_Back Fist (Right_22DOF)A",
            37: "M037 22D037_Side Punch A (Left)A",
            38: "M038 22D038_Side Punch A (Right)A",
            39: "M039 M039",
            40: "M040 22D007_Clap Routine (Must be built into M40)",
            41: "M041 22D016RC_Slight Steps (Forward)",
            42: "M042 22D017RC_Slight Steps (Backward)",
            43: "M043 22D018RC_Slight Walk (Left Side)",
            44: "M044 22D019RC_Micro walking (right side)",
            45: "M045 22D020RC_Standard turning (left)",
            46: "M046 22D021RC_Standard turning (right)",
            47: "M047 22D022RC_Standard walking B (forward)",
            48: "M048 22D023RC_Standard walking B (back)",
            49: "M049 22D024RC_Standard walking (left side)",
            50: "M050 22D025RC_Standard walking (right side)",
            80: "M080 BTC003"
        }
        
        for num, desc in motions.items():
            self.motion_list.insert("", "end", values=(num, desc))
        
        # Motion control frame
        motion_control_frame = ttk.Frame(motion_tab)
        motion_control_frame.pack(fill=tk.X, padx=5, pady=5)
        
        # Motion number entry
        ttk.Label(motion_control_frame, text="Motion Number:").pack(side=tk.LEFT, padx=5)
        self.motion_var = tk.StringVar(value="1")
        motion_entry = ttk.Entry(motion_control_frame, textvariable=self.motion_var, width=5)
        motion_entry.pack(side=tk.LEFT, padx=5)
        
        # Run motion button
        run_btn = ttk.Button(motion_control_frame, text="Run Motion", command=self.on_run_motion)
        run_btn.pack(side=tk.LEFT, padx=5)
        
        # Control panel frame
        control_panel = ttk.Frame(left_frame)
        control_panel.pack(fill=tk.X, pady=5)
        
        # Connection controls
        conn_frame = ttk.Frame(control_panel)
        conn_frame.pack(side=tk.LEFT, padx=5)
        
        # Add COM port selection
        self.port_var = tk.StringVar()
        self.port_combo = ttk.Combobox(conn_frame, textvariable=self.port_var, width=10, state="readonly")
        self.port_combo.pack(side=tk.LEFT, padx=2)
        
        # Connection button
        self.conn_btn = ttk.Button(conn_frame, text="Connect", command=self.on_connect)
        self.conn_btn.pack(side=tk.LEFT, padx=2)
        
        # Refresh ports button
        refresh_btn = ttk.Button(conn_frame, text="⟳", width=3, command=self.refresh_ports)
        refresh_btn.pack(side=tk.LEFT, padx=2)
        
        # Free servos button
        self.free_btn = ttk.Button(conn_frame, text="Free Servos", command=self.on_free_servos, state="disabled")
        self.free_btn.pack(side=tk.LEFT, padx=5)
        
        # Reset button
        self.reset_btn = ttk.Button(conn_frame, text="Reset Robot", command=self.on_reset_robot, state="disabled")
        self.reset_btn.pack(side=tk.LEFT, padx=5)
        
        # Verify servos button
        self.verify_btn = ttk.Button(conn_frame, text="Verify Servos", command=self.on_verify_servos, state="disabled")
        self.verify_btn.pack(side=tk.LEFT, padx=5)
        
        # Wii Remote controls
        wii_frame = ttk.LabelFrame(control_panel, text="Wii Remote")
        wii_frame.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=5)
        
        self.wii_status = ttk.Label(wii_frame, text="Not Connected")
        self.wii_status.pack(side=tk.LEFT, padx=5, pady=5)
        
        self.wii_btn = ttk.Button(wii_frame, text="Connect Wiimote", command=self.on_wii_connect)
        self.wii_btn.pack(side=tk.LEFT, padx=5, pady=5)
        
        # Right pane for traffic monitor
        right_frame = ttk.Frame(paned)
        paned.add(right_frame, weight=1)
        
        self.traffic_monitor = TrafficMonitor(right_frame)
        
        # Initialize ports and status
        self.refresh_ports()
        self.connection_status.config(text="Not connected. Select a COM port and click Connect.")
        
        # Bind keyboard shortcuts
        self.bind("<Control-r>", lambda e: self.on_run_motion())
        self.bind("<Control-c>", lambda e: self.on_connect() if self.conn_btn["text"] == "Connect" else self.on_disconnect())
        self.bind("<Control-f>", lambda e: self.on_free_servos())
        self.bind("<Control-w>", lambda e: self.on_wii_connect())
        self.bind("<Control-t>", lambda e: self.on_reset_robot())
        
        # Start command processing thread
        self._start_command_processor()
        
        # Start connection monitoring
        self._start_connection_monitor()
    
    def _start_connection_monitor(self):
        def monitor_connection():
            if not self.monitoring:
                return
            
            current_time = time.time()
            if current_time - self._last_connection_check >= self._connection_check_interval:
                if self.robot.port and self.robot.port.is_open:
                    try:
                        # Try to read program counter as a keepalive check
                        cmd = [0x03, 0x00, 0x02, 0x0B, 0x00, 0x00]
                        checksum = sum(cmd) & 0xFF
                        cmd.append(checksum)
                        
                        if not self.robot.send_command(cmd):
                            # Connection lost
                            self.check_connection()
                    except:
                        # Connection error
                        self.check_connection()
                    
                self._last_connection_check = current_time
            
            # Schedule next check if still monitoring
            if self.monitoring:
                self.after(int(self._connection_check_interval * 1000), monitor_connection)
        
        self.after(int(self._connection_check_interval * 1000), monitor_connection)
    
    def check_connection(self):
        """Check if connection is still alive and try to reconnect if not."""
        if not self.robot.port or not self.robot.port.is_open:
            self.connection_status.config(text="Lost connection to robot. Attempting to reconnect...")
            if self.robot.connect(self.port_var.get()):
                self.connection_status.config(text="Reconnected to robot")
                return True
            else:
                self.connection_status.config(text="Failed to reconnect to robot")
                self.conn_btn.configure(text="Connect", command=self.on_connect)
                return False
        return True
    
    def on_connect(self):
        """Handle connection button click."""
        if self.conn_btn["text"] == "Connect":
            port = self.port_var.get()
            if not port:
                self.connection_status.config(text="Error: No COM port selected")
                return
                
            self.connection_status.config(text=f"Connecting to robot on {port}...")
            self.traffic_monitor.log_traffic("INFO", f"Attempting to connect on {port}".encode())
            
            if self.robot.connect(port):
                self.conn_btn.configure(text="Disconnect", command=self.on_disconnect)
                self.connection_status.config(text=f"Connected to robot on {port}")
                self.traffic_monitor.log_traffic("INFO", f"Connected to robot on {port}".encode())
                self.port_combo.configure(state="disabled")
                self.free_btn.configure(state="normal")  # Enable Free button when connected
                self.verify_btn.configure(state="normal")  # Enable Verify button when connected
                self.reset_btn.configure(state="normal")  # Enable Reset button when connected
                # Start connection monitoring
                self.monitoring = True
            else:
                self.connection_status.config(text=f"Failed to connect on {port}")
                self.traffic_monitor.log_traffic("ERROR", f"Failed to connect on {port}".encode())
        else:
            self.on_disconnect()
    
    def on_disconnect(self):
        """Handle disconnect button click."""
        # Stop connection monitoring
        self.monitoring = False
        
        # Close robot connection
        if self.robot.port and self.robot.port.is_open:
            self.robot.close()
            self.robot.port = None
        
        # Update UI
        self.conn_btn.configure(text="Connect", command=self.on_connect)
        self.connection_status.config(text="Disconnected from robot")
        self.traffic_monitor.log_traffic("INFO", b"Disconnected from robot")
        self.port_combo.configure(state="readonly")
        self.free_btn.configure(state="disabled")  # Disable Free button when disconnected
        self.verify_btn.configure(state="disabled")  # Disable Verify button when disconnected
        self.reset_btn.configure(state="disabled")  # Disable Reset button when disconnected
    
    def refresh_ports(self):
        """Refresh available COM ports."""
        import serial.tools.list_ports
        ports = [port.device for port in serial.tools.list_ports.comports()]
        self.port_combo['values'] = ports
        if ports:
            if not self.port_var.get() or self.port_var.get() not in ports:
                self.port_var.set(ports[0])
                self.connection_status.config(text=f"Found ports: {', '.join(ports)}")
        else:
            self.connection_status.config(text="No COM ports found. Click refresh to try again.")
    
    def on_traffic(self, direction, data):
        self.traffic_monitor.log_traffic(direction, data)
    
    def on_servo_change(self, servo_id, value):
        """Queue servo position change command."""
        if not self.check_connection():
            return
        self.command_queue.put(("servo", (servo_id, value)))
    
    def on_run_motion(self):
        """Queue motion execution command."""
        if not self.check_connection():
            return
            
        try:
            motion_num = int(self.motion_var.get())
            if motion_num < 1 or (motion_num > 50 and motion_num != 80):
                self.connection_status.config(text=f"Invalid motion number {motion_num}. Must be between 1-50 or 80.")
                return
            
            self.command_queue.put(("motion", motion_num))
            
        except ValueError:
            self.connection_status.config(text="Invalid motion number. Please enter a number between 1-50 or 80.")
    
    def _start_command_processor(self):
        """Start a thread to process robot commands in the background."""
        def process_commands():
            while True:
                try:
                    cmd_type, args = self.command_queue.get()
                    
                    if cmd_type == "quit":
                        break
                        
                    if cmd_type == "servo":
                        servo_id, value = args
                        if self.robot.set_servo_pos(servo_id, value):
                            self.connection_status.config(text=f"Set servo {servo_id} to position {value}")
                        else:
                            self.connection_status.config(text=f"Failed to set servo {servo_id}")
                            self.check_connection()
                    elif cmd_type == "motion":
                        motion_num = args
                        if self.robot.run_motion(motion_num):
                            self.connection_status.config(text=f"Successfully executed motion {motion_num}")
                        else:
                            self.connection_status.config(text=f"Failed to execute motion {motion_num}")
                            self.check_connection()
                    
                    time.sleep(0.05)  # Small delay between commands
                    
                except Exception as e:
                    print(f"Error processing command: {e}")
                    continue
        
        thread = threading.Thread(target=process_commands, daemon=True)
        self._command_threads.append(thread)
        thread.start()
    
    def on_free_servos(self):
        """Handle free servos button click."""
        if not self.check_connection():
            return
            
        if self.robot.free_servos():
            self.connection_status.config(text="All servos freed")
            self.traffic_monitor.log_traffic("INFO", b"Successfully freed all servos")
        else:
            self.connection_status.config(text="Failed to free servos")
            self.traffic_monitor.log_traffic("ERROR", b"Failed to free servos")
            # Try to reconnect on failure
            self.check_connection()
    
    def on_verify_servos(self):
        """Handle verify servos button click."""
        if not self.check_connection():
            return
            
        if self.robot.verify_servos():
            self.connection_status.config(text="All servos verified")
            self.traffic_monitor.log_traffic("INFO", b"Successfully verified all servos")
        else:
            self.connection_status.config(text="Failed to verify servos")
            self.traffic_monitor.log_traffic("ERROR", b"Failed to verify servos")
            # Try to reconnect on failure
            self.check_connection()
    
    def on_reset_robot(self):
        """Handle reset robot button click."""
        if not self.check_connection():
            return
            
        if self.robot.reset_robot():
            self.connection_status.config(text="Robot reset successfully")
            self.traffic_monitor.log_traffic("INFO", b"Robot reset successfully")
        else:
            self.connection_status.config(text="Failed to reset robot")
            self.traffic_monitor.log_traffic("ERROR", b"Failed to reset robot")
            # Try to reconnect on failure
            self.check_connection()
    
    def on_wii_connect(self):
        """Handle Wii Remote connection/disconnection."""
        if not self.wii_active:
            try:
                from wii.wiimote_control import WiiController
                self.wii_controller = WiiController(self.robot)
                if self.wii_controller.connect():
                    self.wii_active = True
                    self.wii_status.config(text="Connected")
                    self.wii_btn.config(text="Disconnect Wiimote")
                    self.connection_status.config(text="Wii Remote connected")
                    self.traffic_monitor.log_traffic("INFO", b"Wii Remote connected")
                    # Start Wii control in a separate thread
                    import threading
                    self.wii_thread = threading.Thread(target=self._wii_control_loop)
                    self.wii_thread.daemon = True
                    self.wii_thread.start()
                else:
                    self.connection_status.config(text="Failed to connect Wii Remote")
                    self.traffic_monitor.log_traffic("ERROR", b"Failed to connect Wii Remote")
            except ImportError:
                self.connection_status.config(text="Wii Remote support not available")
                self.traffic_monitor.log_traffic("ERROR", b"Wii Remote support not available (cwiid not installed)")
        else:
            if self.wii_controller:
                self.wii_controller.disconnect()
                self.wii_active = False
                self.wii_status.config(text="Not Connected")
                self.wii_btn.config(text="Connect Wiimote")
                self.connection_status.config(text="Wii Remote disconnected")
                self.traffic_monitor.log_traffic("INFO", b"Wii Remote disconnected")
    
    def _wii_control_loop(self):
        """Background thread for Wii Remote control."""
        while self.wii_active and self.wii_controller:
            try:
                self.wii_controller.handle_buttons()
                time.sleep(0.05)  # 20Hz update rate
            except Exception as e:
                self.traffic_monitor.log_traffic("ERROR", str(e).encode())
                self.wii_active = False
                break
    
    def on_closing(self):
        """Clean up resources before closing."""
        print("Shutting down...")
        self.monitoring = False  # Stop monitoring thread
        
        # Stop all command processing
        if hasattr(self, 'command_queue'):
            self.command_queue.put(("quit", None))
        
        # Disconnect robot
        if hasattr(self, 'robot'):
            self.robot.disconnect()
        
        # Stop Wii controller
        if self.wii_active and self.wii_controller:
            self.wii_controller.close()
            self.wii_active = False
        
        # Wait for threads to finish
        for thread in self._command_threads:
            if thread.is_alive():
                thread.join(timeout=1.0)
        
        self.quit()
        self.destroy()
    
if __name__ == "__main__":
    app = KondoGUI()
    app.protocol("WM_DELETE_WINDOW", app.on_closing)
    app.mainloop()
