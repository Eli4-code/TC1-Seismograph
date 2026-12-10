# ===========================================================
# Python processing code for Arduino-based seismic recorder
# Compatible with Python 3.6+ and PyQt5
# Reads real-tim data from TC-1 Nerdaq Code
# 
#
# The following Python packages are required:
#
# pip install PyQt5
# pip install pyqtgraph
# pip install numpy
# pip install pandas
# pip install pyserial
#
# ===========================================================

import sys
import serial
import threading
import time
import numpy as np
import pandas as pd
from PyQt5 import QtWidgets, QtGui, QtCore
import pyqtgraph as pg
import serial.tools.list_ports

# ============================================================
# GLOBALS
# ============================================================
collecting = False
arduino = None

times = []
values = []

lock = threading.Lock()

# ------------------------------------------------------------
# NERdaq settings (Arduino Uno, nerdaqII sketch)
# ------------------------------------------------------------
FS = 18.78            # NERdaq output rate: 9615.4 / 512 samples per second
VREF = 5.0            # Uno ADC reference (AVcc) = 5 V
ADC_CENTER = 32768.0  # NERdaq zero level
ADC_FULL = 65536.0    # 16-bit oversampled full scale
CLIP_LOW, CLIP_HIGH = 200, 65300   # raw values this close to the ends = clipped
WINDOW_S = 60         # seconds of data shown on screen
sample_count = 0


# ============================================================
# SERIAL THREAD
# ============================================================
def serial_thread():
    global collecting, arduino, times, values, sample_count

    while collecting:
        try:
            line = arduino.readline().decode('utf-8', errors='ignore').strip()
            if not line:
                continue

            # NERdaq format: one unsigned integer per line (e.g. "32768").
            # If the FREEMEMCHECK debug option is on, lines look like
            # "1319  32768" - the sample is always the LAST number.
            try:
                v = float(line.split()[-1])
            except (ValueError, IndexError):
                continue

            # Time from the fixed NERdaq sample rate (not PC clock), so the
            # time axis and FFT are not affected by USB/serial timing jitter.
            t = sample_count * 1000.0 / FS
            sample_count += 1

            with lock:
                times.append(t)
                values.append(v)

        except Exception as e:
            print("Serial error:", e)
            break


# ============================================================
# PLOT UPDATE
# ============================================================
def update_plot(gui):
    global times, values

    with lock:
        if len(times) == 0:
            return

        cutoff = times[-1] - WINDOW_S * 1000
        idx = np.searchsorted(times, cutoff)

        t = np.array(times[idx:])
        v = np.array(values[idx:])

    # NERdaq values are 16-bit, centered at 32768, on the Uno's 5 V reference
    # (volts at the Arduino A0 pin, relative to the 2.5 V amplifier midpoint)
    gain = 0.5 if gui.gain_box.currentText() == "0.5x" else 1.0   # display only
    voltage = (v - ADC_CENTER) * (VREF / ADC_FULL) * gain

    peak_voltage = np.max(np.abs(voltage))
    clipped = np.any(v <= CLIP_LOW) or np.any(v >= CLIP_HIGH)
    signal_health = "CLIPPED" if clipped else "Healthy"
    V_rms = np.sqrt(np.mean((voltage - np.mean(voltage))**2))

    # FFT (fixed sample rate; amplitude scaled to volts)
    fft_freqs = fft_val = None
    if len(v) > 10:
        v_fft = voltage - np.mean(voltage)
        window = np.hanning(len(v_fft))
        fft_val = np.abs(np.fft.rfft(v_fft * window)) * 2.0 / np.sum(window)
        fft_freqs = np.fft.rfftfreq(len(v_fft), d=1.0 / FS)

        peak_idx = np.argmax(fft_val[1:]) + 1   # skip the DC bin
        peak_freq = fft_freqs[peak_idx]
    else:
        peak_freq = 0

    # Update info box
    gui.info_box.setHtml(
        f"""
    <div style='text-align:center;
                font-size:18px;
                font-weight:bold;
                color:blue;
                padding:6px;'>
        THIS IS A WORKING PROTOTYPE DEVELOPED FOR RESEARCH<br>
        LATEST UPDATE: 7/30/2026
    </div>
    
    <pre style='text-align:left; font-family:monospace;'>
    -- SIGNAL HEALTH --
    Peak Voltage: {peak_voltage:.4f} V (Max: +/-2.50 V)
    {signal_health}
    
    -- Seismic Energy (Signal Strength) --
    V_rms: {V_rms:.4f} V
    
    -- Current Values --
    ADC Value: {v[-1]:.2f}
    Voltage: {voltage[-1]:.4f} V
    Time: {t[-1]:.2f} ms
    Peak Frequency: {peak_freq:.2f} Hz
    </pre>
    """
    )


    gui.plot_widget.hide()
    gui.voltage_plot.show()
    gui.fft_plot.show()

    gui.curve.setData(t, v)
    gui.voltage_curve.setData(t, voltage)

    gui.plot_widget.enableAutoRange(x=True, y=False)
    gui.voltage_plot.enableAutoRange(x=True, y=False)


    if fft_val is not None:
        gui.fft_curve.setData(fft_freqs, fft_val)


# ============================================================
# MAIN WINDOW
# ============================================================
class GeoQuakeGUI(QtWidgets.QWidget):
    def __init__(self):
        super().__init__()

        self.setWindowTitle("GeoQuake Real-Time Geophone Recorder")
        self.resize(1400, 750)
        self.setStyleSheet("background-color: white;")

        # ====================================================
        # MAIN VERTICAL LAYOUT
        # ====================================================
        layout = QtWidgets.QVBoxLayout()
        self.setLayout(layout)

        # ====================================================
        # LOGO ROW
        # ====================================================
        logo_box = QtWidgets.QHBoxLayout()

        geo_logo = QtGui.QPixmap("Geoquake_logo.png")
        geo_label = QtWidgets.QLabel()
        geo_label.setPixmap(geo_logo.scaledToWidth(300))

        logo_box.addStretch()
        logo_box.addWidget(geo_label)
        logo_box.addStretch()

        layout.addLayout(logo_box)

        # ====================================================
        # CONTROLS (UNCHANGED)
        # ====================================================
        control_box = QtWidgets.QHBoxLayout()


        self.port_box = QtWidgets.QComboBox()
        ports = [p.device for p in serial.tools.list_ports.comports()]
        self.port_box.addItems(ports if ports else ["COM%d" % i for i in range(1, 10)])
        self.port_box.setEditable(True)   # can also type a port name

        self.file_box = QtWidgets.QLineEdit("geophone_data_nerdaq.csv")

        self.gain_box = QtWidgets.QComboBox()
        self.gain_box.addItems(["0.5x", "1x"])

        self.rate_box = QtWidgets.QComboBox()
        self.rate_box.addItems(["Fixed Rate - 18.78 Hz (TC-1 Nerdaq)"]) # fs = 9615.4/512 = 18.78 Hz

        self.start_btn = QtWidgets.QPushButton("Start")
        self.stop_btn = QtWidgets.QPushButton("Stop")
        self.stop_btn.setEnabled(False)

        control_box.addWidget(self.start_btn)
        control_box.addWidget(self.stop_btn)
        control_box.addWidget(QtWidgets.QLabel("Port:"))
        control_box.addWidget(self.port_box)
        control_box.addWidget(QtWidgets.QLabel("File:"))
        control_box.addWidget(self.file_box)
        control_box.addWidget(QtWidgets.QLabel("Gain (GUI only):"))
        control_box.addWidget(self.gain_box)
        control_box.addWidget(QtWidgets.QLabel("Sampling Rate:"))
        control_box.addWidget(self.rate_box)

        layout.addLayout(control_box)

        # ====================================================
        # DASHBOARD GRID (3 SECTIONS)
        # ====================================================
        dashboard = QtWidgets.QGridLayout()
        layout.addLayout(dashboard)

        # ====================================================
        # GRID 1 — Voltage Plot (Main Plot)
        # ====================================================
        self.voltage_plot = pg.PlotWidget()

        self.voltage_plot.setStyleSheet("""
           border: 4px solid black;
           border-radius: 6px;
        """)

        self.voltage_plot.setLabel('left', 'Voltage (V)')
        self.voltage_plot.setLabel('bottom', 'Time (ms)')
        self.voltage_plot.showGrid(x=True, y=True)

        self.voltage_plot.setYRange(-2.5, 2.5)
        self.voltage_plot.enableAutoRange(x=True, y=False)
        self.voltage_plot.disableAutoRange()
        self.voltage_plot.setMouseEnabled(x=False, y=False)

        self.voltage_curve = self.voltage_plot.plot([], [], pen='r')

        self.voltage_plot.show()

        dashboard.addWidget(self.voltage_plot, 0, 0, 1, 2)

        # ====================================================
        # GRID 1 — ADC Spectrum (ADC Graph Hidden)
        # ====================================================
        self.plot_widget = pg.PlotWidget()

        self.plot_widget.setStyleSheet("""
           border: 4px solid black;
           border-radius: 6px;
        """)

        self.plot_widget.setLabel('left', 'Amplitude (ADC)')
        self.plot_widget.setLabel('bottom', 'Time (ms)')
        self.plot_widget.showGrid(x=True, y=True)

        self.plot_widget.setYRange(0, 65535)
        self.plot_widget.enableAutoRange(x=True, y=False)
        self.plot_widget.disableAutoRange()
        self.plot_widget.setMouseEnabled(x=False, y=False)

        self.curve = self.plot_widget.plot([], [], pen='b')
        
        self.plot_widget.hide()

        dashboard.addWidget(self.plot_widget, 0, 0, 1, 2)

        # ====================================================
        # GRID 2 — Frequency Domain (bottom-left)
        # ====================================================
        self.fft_plot = pg.PlotWidget()
        self.fft_plot.setStyleSheet("""
           border: 4px solid black;
           border-radius: 6px;
        """)
        self.fft_plot.setLabel('left', 'Amplitude (V)')
        self.fft_plot.setLabel('bottom', 'Frequency (Hz)')
        self.fft_plot.showGrid(x=True, y=True)
        
        self.fft_plot.setMouseEnabled(x=False, y=False)

        self.fft_curve = self.fft_plot.plot([], [], pen='b')

        self.fft_plot.setMinimumSize(350, 300)

        dashboard.addWidget(self.fft_plot, 1, 0)

        # ====================================================
        # GRID 3 — Black Info Box (bottom-right)
        # ====================================================
        self.info_box = QtWidgets.QTextEdit()
        self.info_box.setReadOnly(True)
        self.info_box.setStyleSheet("""
            background-color: black;
            color: blue;
            font-size: 16px;
            border: 3px solid #333;
            border-radius: 6px;
        """)

        dashboard.addWidget(self.info_box, 1, 1)

        # ====================================================
        # BOTTOM NC STATE LOGO
        # ====================================================
        nc_logo_bottom = QtGui.QPixmap("NCState_logo.png")
        nc_label_bottom = QtWidgets.QLabel()
        nc_label_bottom.setPixmap(nc_logo_bottom.scaledToWidth(100))
        nc_label_bottom.setAlignment(QtCore.Qt.AlignCenter)

        layout.addWidget(nc_label_bottom)

        # ====================================================
        # TIMER
        # ====================================================
        self.timer = QtCore.QTimer()
        self.timer.timeout.connect(lambda: update_plot(self))

        # ====================================================
        # BUTTON CONNECTIONS
        # ====================================================
        self.start_btn.clicked.connect(self.start)
        self.stop_btn.clicked.connect(self.stop)

    # ========================================================
    # START
    # ========================================================
    def start(self):
        global collecting, arduino, times, values, sample_count

        collecting = True
        times = []
        values = []
        sample_count = 0

        try:
            arduino = serial.Serial(self.port_box.currentText(), 9600, timeout=1)
            time.sleep(2)               # opening the port resets the Uno
            arduino.reset_input_buffer()  # drop any partial startup lines
        except Exception as e:
            print("Serial error:", e)
            collecting = False
            return

        self.start_btn.setEnabled(False)
        self.stop_btn.setEnabled(True)

        threading.Thread(target=serial_thread, daemon=True).start()
        self.timer.start(50)

    # ========================================================
    # STOP
    # ========================================================
    def stop(self):
        global collecting, arduino, times, values

        collecting = False
        self.timer.stop()

        try:
            arduino.close()
        except:
            pass

        v_arr = np.array(values)
        df = pd.DataFrame({"time_ms": np.array(times),
                           "value": v_arr,
                           "voltage_V": (v_arr - ADC_CENTER) * (VREF / ADC_FULL)})
        df.to_csv(self.file_box.text(), index=False)
        print("Saved:", self.file_box.text())

        self.start_btn.setEnabled(True)
        self.stop_btn.setEnabled(False)


# ============================================================
# RUN APP
# ============================================================
if __name__ == "__main__":
    app = QtWidgets.QApplication(sys.argv)
    window = GeoQuakeGUI()
    window.show()
    sys.exit(app.exec_())