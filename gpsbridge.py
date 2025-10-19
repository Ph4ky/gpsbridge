#!/usr/bin/env python3
import serial
import smbus2
import socket
import time
import math
import pynmea2
from flask import Flask, render_template_string, redirect, url_for, jsonify
import threading
from collections import deque

app = Flask(__name__)

UDP_IP = '127.0.0.1'
UDP_PORT_GPS = 5000
UDP_PORT_COMPASS = 5000  # Changed: KrakenSDR expects both GPS and compass on same port
MY_STATION = 'hb9hdh-st2'
MY_IP = '172.25.102.161'
OTHER_STATION = 'hb9hdh-st1'
OTHER_IP = '172.25.200.107'
OTHER_LAT = 47.377123
OTHER_LON = 8.530988

gps_serial = serial.Serial('/dev/ttyAMA0', baudrate=9600, timeout=1)
bus = smbus2.SMBus(1)
QMC5883L_ADDR = 0x0D

def init_compass():
    bus.write_byte_data(QMC5883L_ADDR, 0x0B, 0x01)
    bus.write_byte_data(QMC5883L_ADDR, 0x09, 0x1D)
init_compass()

x_offset = 0
y_offset = 0
x_scale = 1
y_scale = 1
bridge_running = False
bridge_thread = None
last_gps = ""
last_heading = 0.0
last_lat = None
last_lon = None
last_num_sats = 0
calibration_in_progress = False
calibration_countdown = 0
heading_buffer = deque(maxlen=5)
gps_reader_running = True
gps_fix = False
gps_fix_last_seen = 0
gps_lock = threading.Lock()

def read_word(reg_l, reg_h):
    l = bus.read_byte_data(QMC5883L_ADDR, reg_l)
    h = bus.read_byte_data(QMC5883L_ADDR, reg_h)
    val = (h << 8) | l
    if val >= 32768:
        val -= 65536
    return val

def read_raw_compass():
    x = read_word(0x00, 0x01)
    y = read_word(0x02, 0x03)
    z = read_word(0x04, 0x05)
    return x, y, z

def calibrate_compass(duration_sec=30):
    global x_offset, y_offset, x_scale, y_scale
    global calibration_in_progress, calibration_countdown
    calibration_in_progress = True
    calibration_countdown = duration_sec
    xmin = ymin = 32767
    xmax = ymax = -32768
    start_time = time.time()
    while (time.time() - start_time) < duration_sec:
        x, y, z = read_raw_compass()
        xmin = min(xmin, x)
        xmax = max(xmax, x)
        ymin = min(ymin, y)
        ymax = max(ymax, y)
        time.sleep(0.05)
        calibration_countdown = max(0, duration_sec - int(time.time()-start_time))
    x_offset = (xmax + xmin) / 2
    y_offset = (ymax + ymin) / 2
    x_range = xmax - xmin if (xmax - xmin) else 1
    y_range = ymax - ymin if (ymax - ymin) else 1
    x_scale = 2 / x_range
    y_scale = 2 / y_range
    calibration_in_progress = False
    calibration_countdown = 0

def read_compass():
    x, y, z = read_raw_compass()
    x = (x - x_offset) * x_scale
    y = (y - y_offset) * y_scale
    angle = math.degrees(math.atan2(y, x))
    if angle < 0:
        angle += 360
    with gps_lock:
        heading_buffer.append(angle)
        avg_heading = sum(heading_buffer) / len(heading_buffer)
    return avg_heading

def compass_azimuth(deg):
    dirs = ['N', 'N-O', 'O', 'S-O', 'S', 'S-W', 'W', 'N-W']
    ix = round(deg / 45) % 8
    return dirs[ix]

def calculate_nmea_checksum(sentence):
    checksum = 0
    for c in sentence:
        checksum ^= ord(c)
    return f"{checksum:02X}"

def create_hchdg_sentence(heading):
    # Sentence: $HCHDG,xxx.x,,,*hh\r\n
    sentence = f"HCHDG,{heading:.1f},,,"
    checksum = calculate_nmea_checksum(sentence)
    return f"${sentence}*{checksum}\r\n"

def read_gps():
    return gps_serial.readline().decode('ascii', errors='replace').strip()

def haversine(lat1, lon1, lat2, lon2):
    if lat1 is None or lon1 is None or lat2 is None or lon2 is None:
        return None
    R = 6371.0
    phi1, phi2 = math.radians(lat1), math.radians(lat2)
    dphi = math.radians(lat2 - lat1)
    dlambda = math.radians(lon2 - lon1)
    a = (math.sin(dphi / 2) ** 2 +
         math.cos(phi1) * math.cos(phi2) * math.sin(dlambda / 2) ** 2)
    dist = R * 2 * math.atan2(math.sqrt(a), math.sqrt(1 - a))
    return dist * 1000

def send_udp(data, port, ip=UDP_IP):
    try:
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        if not data.endswith('\r\n'):
            data_to_send = data.rstrip('\n').rstrip('\r') + '\r\n'
        else:
            data_to_send = data
        sock.sendto(data_to_send.encode('ascii', errors='ignore'), (ip, port))
        sock.close()
    except Exception as e:
        print("UDP send error:", e)

def gps_reader_loop():
    global last_lat, last_lon, gps_fix, gps_fix_last_seen, last_num_sats
    while gps_reader_running:
        gps_data = read_gps()
        try:
            msg = pynmea2.parse(gps_data)
            if isinstance(msg, pynmea2.types.talker.GGA):
                if int(getattr(msg, 'gps_qual', 0)) > 0 and msg.latitude and msg.longitude:
                    lat = msg.latitude
                    lon = msg.longitude
                    num_sats = int(msg.num_sats) if msg.num_sats else 0
                    with gps_lock:
                        last_lat, last_lon = lat, lon
                        gps_fix = True
                        gps_fix_last_seen = time.time()
                        last_num_sats = num_sats
            elif isinstance(msg, pynmea2.types.talker.RMC):
                if msg.status == 'A' and msg.latitude and msg.longitude:
                    lat = msg.latitude
                    lon = msg.longitude
                    with gps_lock:
                        last_lat, last_lon = lat, lon
                        gps_fix = True
                        gps_fix_last_seen = time.time()
        except Exception:
            pass
        with gps_lock:
            if time.time() - gps_fix_last_seen > 5:
                gps_fix = False
                last_num_sats = 0
        time.sleep(1)

def bridge_loop():
    global last_lat, last_lon, last_gps, last_heading
    while bridge_running:
        gps_data = read_gps()
        heading = read_compass()
        nmea_heading = create_hchdg_sentence(heading)
        if gps_data.startswith('$'):
            try:
                msg = pynmea2.parse(gps_data)
                if hasattr(msg, 'latitude') and hasattr(msg, 'longitude'):
                    lat = msg.latitude
                    lon = msg.longitude
                    with gps_lock:
                        last_lat, last_lon = lat, lon
            except Exception:
                pass
            send_udp(gps_data, UDP_PORT_GPS)
        send_udp(nmea_heading, UDP_PORT_COMPASS)
        with gps_lock:
            last_heading = heading
        time.sleep(1)

@app.route("/")
def index():
    with gps_lock:
        b_running = bridge_running
        c_progress = calibration_in_progress
        xo = x_offset
        yo = y_offset
        xs = x_scale
        ys = y_scale
    return render_template_string("""
<html>
<head>
    <style>
        body { background-color:black; color:#90ee90; font-family:Arial,sans-serif; text-align:center; padding-top:50px; }
        button { background-color:#006400; color:#90ee90; border:none; padding:15px 30px; margin:10px; font-size:18px; cursor:pointer; border-radius:5px; }
        button:disabled { background-color:#003300; color:#556b2f; cursor:not-allowed; }
        .countdown { font-size:32px; margin-top:30px; }
        .databox { margin-top:35px; background:#111; border-radius:10px; padding:10px 20px; display:inline-block; }
    </style>
    <script>
        function pollStatus() {
            fetch('/status').then(r => r.json()).then(data => {
                document.getElementById('offsets').innerText =
                    "Kompass Offsets: x_offset=" + data.x_offset + ", y_offset=" + data.y_offset +
                    " | Skalen: x_scale=" + data.x_scale + ", y_scale=" + data.y_scale;
                document.getElementById('gps').innerText = data.gps_coords;
                document.getElementById('gps_fix').innerText = data.gps_fix ? "GPS Fix vorhanden" : "Kein GPS Fix";
                if (data.bridge_running) {
                    document.getElementById('heading').innerText = data.heading.toFixed(1) + "° (" + data.heading_dir + ")";
                } else {
                    document.getElementById('heading').innerText = "-";
                }
                if (data.distance_str) {
                    document.getElementById('distance').innerText = "Distanz zu " + data.other_station + ": " + data.distance_str;
                } else {
                    document.getElementById('distance').innerText = "Distanz zu " + data.other_station + ": -";
                }
                if (data.calibration_in_progress) {
                    document.getElementById('countdown').style.display = "";
                    document.getElementById('countdown').innerText = "Kalibrierung: " + data.calibration_countdown + "s";
                } else {
                    document.getElementById('countdown').style.display = "none";
                }
                document.getElementById('satellites').innerText = "Satelliten in Sicht: " + data.num_sats;
            });
        }
        setInterval(pollStatus, 1000);
        window.onload = pollStatus;
    </script>
</head>
<body>
    <h1>KrakenSDR Compass Bridge (QMC588L)</h1>
    <h2>HB9HDH</h2>
    <p><b>Station:</b> {{ my_station }}<br><b>IP:</b> {{ my_ip }}</p>
    <form method="POST" action="/calibrate" style="display:inline;">
        <button type="submit" {{ 'disabled' if calibration_in_progress }}>Kalibrierung starten</button>
    </form>
    <form method="POST" action="/start_bridge" style="display:inline;">
        <button type="submit" {{ 'disabled' if bridge_running or calibration_in_progress }}>Bridge starten</button>
    </form>
    <form method="POST" action="/stop_bridge" style="display:inline;">
        <button type="submit" {{ '' if bridge_running else 'disabled' }}>Bridge stoppen</button>
    </form>
    <p id="offsets">Kompass Offsets: x_offset={{ x_offset }}, y_offset={{ y_offset }} | Skalen: x_scale={{ x_scale }}, y_scale={{ y_scale }}</p>
    <div id="countdown" class="countdown" style="display:none;">Kalibrierung: 0s</div>
    <div class="databox">
        <h2>Live Werte</h2>
        <p>GPS Koordinaten: <span id="gps">-</span></p>
        <p>GPS Status: <span id="gps_fix">-</span></p>
        <p>Satelliten in Sicht: <span id="satellites">-</span></p>
        <p>Kompass: <span id="heading">-</span></p>
        <p id="distance">Distanz zu {{ other_station }}: -</p>
    </div>
    <p style="margin-top:40px;"><b>UDP Ziel:</b> {{ udp_ip }}<br>
       <b>Port GPS:</b> {{ udp_port_gps }}, <b>Port Kompass:</b> {{ udp_port_compass }}</p>
</body>
</html>
""",
    my_station=MY_STATION,
    my_ip=MY_IP,
    other_station=OTHER_STATION,
    other_ip=OTHER_IP,
    bridge_running=b_running,
    calibration_in_progress=c_progress,
    x_offset=f"{xo:.2f}",
    y_offset=f"{yo:.2f}",
    x_scale=f"{xs:.3f}",
    y_scale=f"{ys:.3f}",
)

@app.route("/status")
def status():
    with gps_lock:
        gps_coords_str = "-"
        fix = gps_fix
        sats = last_num_sats
        l_lat, l_lon = last_lat, last_lon
        lh = last_heading
        b_running = bridge_running
        c_progress = calibration_in_progress
        c_countdown = calibration_countdown
    distance_str = "-"
    if OTHER_LAT is not None and OTHER_LON is not None and l_lat is not None and l_lon is not None:
        dist = haversine(l_lat, l_lon, OTHER_LAT, OTHER_LON)
        if dist is not None:
            distance_str = f"{dist:.1f} m"
    return jsonify(
        bridge_running=b_running,
        calibration_in_progress=c_progress,
        calibration_countdown=c_countdown,
        x_offset=f"{x_offset:.2f}",
        y_offset=f"{y_offset:.2f}",
        x_scale=f"{x_scale:.3f}",
        y_scale=f"{y_scale:.3f}",
        gps_coords=gps_coords_str,
        gps_fix=fix,
        heading=lh if b_running else 0.0,
        heading_dir=compass_azimuth(lh) if b_running else "-",
        distance_str=distance_str,
        other_station=OTHER_STATION,
        other_ip=OTHER_IP,
        num_sats=sats
    )

@app.route("/calibrate", methods=["POST"])
def calibrate():
    with gps_lock:
        c_progress = calibration_in_progress
        b_running = bridge_running
    if not c_progress and not b_running:
        threading.Thread(target=calibrate_compass, daemon=True).start()
    return redirect(url_for("index"))

@app.route("/start_bridge", methods=["POST"])
def start_bridge():
    global bridge_running, bridge_thread
    with gps_lock:
        b_running = bridge_running
        c_progress = calibration_in_progress
    if not b_running and not c_progress:
        with gps_lock:
            bridge_running = True
        bridge_thread = threading.Thread(target=bridge_loop, daemon=True)
        bridge_thread.start()
    return redirect(url_for("index"))

@app.route("/stop_bridge", methods=["POST"])
def stop_bridge():
    global bridge_running
    with gps_lock:
        bridge_running = False
    return redirect(url_for("index"))

if __name__ == "__main__":
    threading.Thread(target=gps_reader_loop, daemon=True).start()
    app.run(host="0.0.0.0", port=8090)
