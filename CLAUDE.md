# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project Overview

**Kompass** is a GPS and compass bridge application for KrakenSDR that reads data from a GPS module (via serial UART) and a QMC5883L magnetometer compass (via I2C), then forwards NMEA sentences via UDP to specified endpoints. It includes a Flask web interface for calibration, monitoring, and control.

The application runs on a Raspberry Pi (or similar) hardware with:
- GPS module on `/dev/ttyAMA0` (9600 baud)
- QMC5883L compass on I2C bus 1, address 0x0D
- Web interface on port 8090

## Hardware Dependencies

This code is designed for specific hardware:
- **GPS Module**: Connected via serial UART at `/dev/ttyAMA0`
- **QMC5883L Magnetometer**: Connected via I2C (bus 1, address 0x0D)
- Runs on Raspberry Pi or similar Linux ARM device

Changes to serial ports or I2C addressing require modifications to the constants at the top of `gpsbridge.py`.

## Running the Application

```bash
# Run the GPS bridge application
python3 gpsbridge.py
```

The web interface will be accessible at `http://<device-ip>:8090`.

## Key Configuration

All configuration is done via constants at the top of `gpsbridge.py:14-22`:

```python
UDP_IP = '127.0.0.1'           # Target IP for UDP packets
UDP_PORT_GPS = 5000             # UDP port for GPS NMEA sentences
UDP_PORT_COMPASS = 5050         # UDP port for compass NMEA sentences
MY_STATION = 'hb9hdh-st2'       # This station's identifier
MY_IP = '172.25.102.161'        # This station's IP address
OTHER_STATION = 'hb9hdh-st1'    # Remote station identifier
OTHER_IP = '172.25.200.107'     # Remote station IP address
OTHER_LAT = 47.377123           # Remote station latitude (for distance calc)
OTHER_LON = 8.530988            # Remote station longitude (for distance calc)
```

## Architecture

### Threading Model

The application uses three concurrent threads:
1. **GPS Reader Thread** (`gps_reader_loop` at line 148): Continuously reads GPS serial data, parses NMEA sentences (GGA/RMC), and updates global GPS fix status and coordinates
2. **Bridge Thread** (`bridge_loop` at line 180): When started via web UI, reads GPS and compass data every second and forwards via UDP
3. **Flask Main Thread**: Handles HTTP requests for the web interface

Thread synchronization uses `gps_lock` (threading.Lock) to protect shared state including GPS coordinates, heading data, and control flags.

### Data Flow

1. **GPS Data**: Serial → pynmea2 parser → global state (`last_lat`, `last_lon`, `gps_fix`) → UDP (if bridge running)
2. **Compass Data**: I2C raw values → calibration applied → smoothing buffer (5 samples) → HCHDG NMEA sentence → UDP
3. **Web Interface**: Polls `/status` endpoint every 1s to update live data display

### Compass Calibration

The QMC5883L magnetometer requires calibration (`calibrate_compass` at line 66):
- Runs for 30 seconds
- Collects min/max X and Y values (user should rotate device 360°)
- Calculates offsets and scale factors
- Applied to all subsequent readings via `read_compass` at line 91

### NMEA Sentence Generation

Creates custom HCHDG (heading) sentences (`create_hchdg_sentence` at line 114):
- Format: `$HCHDG,xxx.x,,,*hh\r\n`
- Includes proper NMEA checksum calculation
- Sent via UDP to port 5050

## Dependencies

```
pyserial      # Serial port communication (GPS module)
smbus2        # I2C communication (QMC5883L compass)
flask         # Web interface
pynmea2       # NMEA sentence parsing
```

Install with: `pip3 install pyserial smbus2 flask pynmea2`

## Web Interface Workflow

1. **Calibrate Compass**: POST to `/calibrate` → starts 30s calibration thread → rotate device during countdown
2. **Start Bridge**: POST to `/start_bridge` → enables UDP forwarding of GPS + compass data
3. **Stop Bridge**: POST to `/stop_bridge` → disables UDP forwarding
4. **Monitor**: GET `/status` → returns JSON with GPS fix, coordinates, heading, distance to remote station, satellite count

States are mutually exclusive: calibration blocks bridge start, and vice versa.

## Distance Calculation

Uses Haversine formula (`haversine` at line 123) to calculate distance in meters between current GPS position and the configured remote station (`OTHER_LAT`, `OTHER_LON`).

## Important Notes

- All GPS coordinates are expected in decimal degrees (DD format)
- Compass heading is smoothed using a 5-sample moving average buffer
- GPS fix status expires after 5 seconds of no valid GGA/RMC messages
- UDP packets are always terminated with `\r\n` (NMEA standard)
- The application uses daemon threads, so they terminate when the main Flask app exits
