# Tam entegre edilmiş Python dosyası: Lidar + Karar Verme + Arduino Komut + Görselleştirme

import serial
import struct
import time
import math
from collections import deque
import asyncio
import platform
import pygame
import pygame.gfxdraw

class LidarParser:
    def __init__(self, port='COM5', baudrate=115200, timeout=0.001):
        self.port = port
        self.baudrate = baudrate
        self.timeout = timeout
        self.ser = None
        self.buffer = b''
        self.HEADER = 0x54
        self.PACKET_LENGTH_BYTE = 0x2C
        self.TOTAL_PACKET_SIZE = self.PACKET_LENGTH_BYTE + 2
        self.POINT_COUNT = 12

    def connect(self):
        try:
            self.ser = serial.Serial(
                port=self.port,
                baudrate=self.baudrate,
                bytesize=serial.EIGHTBITS,
                parity=serial.PARITY_NONE,
                stopbits=serial.STOPBITS_ONE,
                timeout=self.timeout
            )
            if self.ser.isOpen():
                print(f"Seri porta başarıyla bağlanıldı: {self.port}")
                self.ser.flushInput()
                self.buffer = b''
                return True
            return False
        except serial.SerialException as e:
            print(f"Seri porta bağlanırken hata oluştu: {e}")
            return False
        except ValueError as e:
            print(f"Seri port parametreleri geçersiz: {e}")
            return False

    def disconnect(self):
        if self.ser and self.ser.isOpen():
            self.ser.close()
            print(f"Seri port bağlantısı kesildi: {self.port}")

    def read_packet(self):
        while True:
            if self.ser.in_waiting > 0:
                self.buffer += self.ser.read(self.ser.in_waiting)

            header_index = self.buffer.find(self.HEADER.to_bytes(1, 'little'))

            if header_index == -1:
                if len(self.buffer) > 2 * self.TOTAL_PACKET_SIZE:
                    self.buffer = b''
                return None

            self.buffer = self.buffer[header_index:]

            if len(self.buffer) < self.TOTAL_PACKET_SIZE:
                return None

            if self.buffer[1] != self.PACKET_LENGTH_BYTE:
                self.buffer = self.buffer[1:]
                continue

            full_packet = self.buffer[:self.TOTAL_PACKET_SIZE]
            self.buffer = self.buffer[self.TOTAL_PACKET_SIZE:]

            return self._parse_packet(full_packet)

    def _parse_packet(self, packet_bytes):
        try:
            speed_raw = struct.unpack_from('<H', packet_bytes, 2)[0]
            speed_deg_per_sec = speed_raw / 100.0
            start_angle_raw = struct.unpack_from('<H', packet_bytes, 4)[0]
            start_angle_deg = start_angle_raw / 100.0
            end_angle_raw = struct.unpack_from('<H', packet_bytes, 42)[0]
            end_angle_deg = end_angle_raw / 100.0
            timestamp_raw = struct.unpack_from('<H', packet_bytes, 44)[0]
            timestamp_ms = timestamp_raw
            measurements = []
            angle_span = (end_angle_deg - start_angle_deg) if end_angle_deg >= start_angle_deg else (360.0 - start_angle_deg + end_angle_deg)
            angle_step = angle_span / (self.POINT_COUNT - 1)
            for i in range(self.POINT_COUNT):
                offset = 6 + (i * 3)
                distance_raw = struct.unpack_from('<H', packet_bytes, offset)[0]
                confidence = packet_bytes[offset + 2]
                distance_mm = distance_raw
                angle_point_deg = (start_angle_deg + (i * angle_step)) % 360.0
                if distance_mm > 0:
                    measurements.append({
                        'angle': angle_point_deg,
                        'distance_mm': distance_mm,
                        'confidence': confidence,
                        'raw_distance': distance_raw,
                        'timestamp': timestamp_ms
                    })
            return {
                'speed': speed_deg_per_sec,
                'start_angle': start_angle_deg,
                'end_angle': end_angle_deg,
                'timestamp': timestamp_ms,
                'measurements': measurements
            } if measurements else None
        except Exception as e:
            print(f"Paket ayrıştırma hatası: {e} - Paket boyutu: {len(packet_bytes)}")
            return None

class NavigationController:
    def __init__(self, obstacle_threshold_mm=250):
        self.obstacle_threshold_mm = obstacle_threshold_mm
        self.front_angle_range = (135, 225)
        self.left_angle_range = (225, 315)
        self.right_angle_range = (45, 135)
        self.min_confidence = 20
        self.measurement_cache = deque(maxlen=2)
        self.last_decision = "S" # Changed default to 'S' for Stop
        self.decision_timestamp = 0
        self.decision_lock_duration = 1.0
        self.turning_to_sector = None

    def _is_angle_in_range(self, angle, angle_range):
        start_angle, end_angle = angle_range
        norm_start = (start_angle + 360) % 360
        norm_end = (end_angle + 360) % 360
        norm_angle = (angle + 360) % 360
        return norm_start <= norm_angle <= norm_end if norm_start <= norm_end else norm_angle >= norm_start or norm_angle <= norm_end

    def _get_min_distance_in_sector(self, measurements, angle_range):
        min_dist = float('inf')
        valid = [m for m in measurements if m['confidence'] >= self.min_confidence and self._is_angle_in_range(m['angle'], angle_range)]
        for m in valid:
            min_dist = min(min_dist, m['distance_mm'])
        return (min_dist, valid) if valid else (None, [])

    def _is_sector_clear(self, measurements, angle_range):
        min_dist, _ = self._get_min_distance_in_sector(measurements, angle_range)
        return True if min_dist is None else min_dist > self.obstacle_threshold_mm

    def update_cache(self, lidar_scan_data):
        if lidar_scan_data and 'measurements' in lidar_scan_data:
            self.measurement_cache.append(lidar_scan_data['measurements'])

    def get_all_measurements(self):
        all_measurements = []
        for lst in self.measurement_cache:
            all_measurements.extend(lst)
        return all_measurements

    def make_decision(self, lidar_scan_data):
        current_time = time.time()
        self.update_cache(lidar_scan_data)
        all_measurements = self.get_all_measurements()
        if not all_measurements:
            self.last_decision = "S" # Changed decision to 'S'
            return self.last_decision

        min_dist_front, front_measurements = self._get_min_distance_in_sector(all_measurements, self.front_angle_range)
        if not front_measurements:
            return self.last_decision

        if self.turning_to_sector and (current_time - self.decision_timestamp) < self.decision_lock_duration:
            return self.last_decision

        is_front_clear = min_dist_front > self.obstacle_threshold_mm if min_dist_front else True
        if is_front_clear:
            self.last_decision = "F"
            self.turning_to_sector = None
            self.decision_timestamp = current_time
            print(f"Ön açık, ileri: {min_dist_front:.0f} mm")
            return "F"
        else:
            print(f"Ön kapalı: {min_dist_front:.0f} mm")
            min_dist_left, _ = self._get_min_distance_in_sector(all_measurements, self.left_angle_range)
            min_dist_right, _ = self._get_min_distance_in_sector(all_measurements, self.right_angle_range)
            left_clear = self._is_sector_clear(all_measurements, self.left_angle_range)
            right_clear = self._is_sector_clear(all_measurements, self.right_angle_range)
            decision = "S" # Changed decision to 'S'
            if left_clear and right_clear:
                decision = "L" if (min_dist_left or 0) >= (min_dist_right or 0) else "R"
            elif left_clear:
                decision = "L"
            elif right_clear:
                decision = "R"
            self.last_decision = decision
            self.turning_to_sector = 'left' if decision == "L" else ('right' if decision == "R" else None)
            self.decision_timestamp = current_time
            print(f"Karar: {decision}")
            return decision

class LidarVisualizer:
    def __init__(self, nav_controller, width=800, height=800, max_distance_mm=5000):
        self.width, self.height = width, height
        self.max_distance_mm = max_distance_mm
        self.scale = (min(width, height) / 2) / max_distance_mm
        self.screen = None
        self.all_scan_points = {}
        self.font = None
        self.last_decision = "N/A"
        self.nav_controller = nav_controller

    def setup(self):
        pygame.init()
        self.screen = pygame.display.set_mode((self.width, self.height))
        pygame.display.set_caption("LIDAR Haritalama (Anlık Veri)")
        self.font = pygame.font.SysFont("Arial", 20)

    def polar_to_cartesian(self, distance_mm, angle_deg):
        if distance_mm > self.max_distance_mm or distance_mm <= 0:
            return None
        angle_rad = math.radians(angle_deg)
        x = distance_mm * math.cos(angle_rad) * self.scale
        y = distance_mm * math.sin(angle_rad) * self.scale
        return self.width / 2 + x, self.height / 2 - y

    def update_points(self, new_measurements):
        for m in new_measurements:
            angle = round(m['angle'], 1)
            self.all_scan_points[angle] = m

    def update_decision(self, decision):
        self.last_decision = decision

    def draw(self):
        self.screen.fill((0, 0, 0))
        center = (self.width // 2, self.height // 2)
        for r in [1000, 2000]:
            pygame.draw.circle(self.screen, (50, 50, 50), center, int(r * self.scale), 1)
        pygame.draw.circle(self.screen, (0, 255, 0), center, 10)
        for m in self.all_scan_points.values():
            pt = self.polar_to_cartesian(m['distance_mm'], m['angle'])
            if pt:
                pygame.gfxdraw.pixel(self.screen, int(pt[0]), int(pt[1]), (255, 255, 255))
        min_dist_front, _ = self.nav_controller._get_min_distance_in_sector(list(self.all_scan_points.values()), (135, 225))
        dist_str = f"{min_dist_front:.0f}" if min_dist_front else "Veri Yok"
        nav_text = self.font.render(f"Karar: {self.last_decision}", True, (255, 255, 255))
        dist_text = self.font.render(f"Anlık Ön Mesafe: {dist_str} mm", True, (255, 255, 255))
        self.screen.blit(nav_text, (10, 10))
        self.screen.blit(dist_text, (10, 40))
        pygame.display.flip()

    def handle_events(self):
        for e in pygame.event.get():
            if e.type == pygame.QUIT:
                return False
        return True

async def main():
    lidar_parser = LidarParser()
    nav_controller = NavigationController(obstacle_threshold_mm=250)
    visualizer = LidarVisualizer(nav_controller)

    try:
        # NOTE: You MUST change 'COM6' to the correct serial port for your Arduino.
        # Check the Arduino IDE to find the right port.
        arduino_ser = serial.Serial('COM6', 9600, timeout=0.1)
        time.sleep(2) # Wait for the Arduino to reset
        print("Arduino bağlantısı başarılı.")
    except Exception as e:
        print(f"Arduino bağlantı hatası: {e}")
        return

    visualizer.setup()

    if not lidar_parser.connect():
        return

    current_decision = "S" # Changed default to 'S'
    last_sent_command = ""

    try:
        print("Otonom sürüş ve görselleştirme başlatıldı.")
        while visualizer.handle_events():
            packet = lidar_parser.read_packet()
            if packet:
                current_decision = nav_controller.make_decision(packet)
                visualizer.update_points(packet['measurements'])
                
                # Check if the decision has changed to avoid spamming the Arduino
                if current_decision != last_sent_command:
                    # The decision from the navigation controller is already 'F', 'L', 'R', or 'S'
                    try:
                        arduino_ser.write(current_decision.encode('utf-8'))
                        last_sent_command = current_decision
                        print(f"Arduino'ya gönderilen komut: {current_decision}")
                    except Exception as e:
                        print(f"Komut gönderme hatası: {e}")

            visualizer.update_decision(current_decision)
            visualizer.draw()
            await asyncio.sleep(0.001)
    except KeyboardInterrupt:
        print("Klavye kesmesi ile durduruldu.")
    finally:
        lidar_parser.disconnect()
        arduino_ser.close()
        pygame.quit()

if __name__ == "__main__":
    if platform.system() == "Emscripten":
        asyncio.ensure_future(main())
    else:
        asyncio.run(main())