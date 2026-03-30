from __future__ import print_function
import time
from dronekit import LocationGlobal, connect, Vehicle, VehicleMode, LocationGlobalRelative
import math
from typing import Optional

class App:
    _instance: Optional["App"] = None
    _initialized: bool = False

    port: str = 'tcp:127.0.0.1:5762'
    
    vehicle: Optional[Vehicle] = None
    target_altitude: Optional[float] = None
    destination_point: Optional[LocationGlobalRelative] = None
    hovering_throttle: int = 0
    taking_off_throttle: int = 1400

    def __new__(cls, *args, **kwargs):
        if cls._instance is None:
            cls._instance = super().__new__(cls)
        return cls._instance

    def __init__(self, target_altitude: float, destination_point: LocationGlobalRelative):
        if self._initialized:
            print(f"WARNING: Singleton already initialized")
            return

        self._initialized = True
        self.vehicle = None
        self.target_altitude = target_altitude
        self.destination_point = destination_point
    
    def run(self):
        self.connect_to_sitl()
        self.setting_up_simulation()
        self.prepare_vehicle()
        self.taking_off()
        self.stabilizing_vertical_speed()
        self.stabilize_to_target_altitude()
        self.rotating_to_target()
        self.moving_to_target()
        self.shut_down()

    def connect_to_sitl(self):
        print("🔄 Connecting to SITL...")
        try:
            self.vehicle = connect(self.port, wait_ready=True)
            print("INFO: ✅ Connected to SITL")
        except Exception:
            print("ERROR: ❌ Connection failed")
            self.vehicle = None

    def setting_up_simulation(self):
        print("🔄 Setting up simulation...")
        if self.vehicle is None:
            print(f"ERROR: ❌ Vehicle is not initialized")
            return

        self.vehicle.parameters['SIM_WIND_SPD'] = 4
        self.vehicle.parameters['SIM_WIND_DIR'] = 30
        self.vehicle.parameters['SIM_WIND_TURB'] = 2
        self.vehicle.parameters['SIM_WIND_TURB_FREQ'] = 0.2
        time.sleep(5)
        print("INFO: ✅ Simulation is ready")

    def prepare_vehicle(self):
        print("🔄 Preparing vehicle...")
        if self.vehicle is None:
            print(f"ERROR: ❌ Vehicle is not initialized")
            return
        
        print("INFO: Disabling arming checks...")
        self.vehicle.parameters['ARMING_CHECK'] = 0

        print("INFO: Waiting for vehicle to become armable...")
        while not self.vehicle.is_armable:
            print("INFO: Not armable yet...")
            time.sleep(1)

        print("INFO: Arming vehicle...")
        self.vehicle.armed = True
        while not self.vehicle.armed:
            print("INFO: Waiting for arming...")
            time.sleep(1)

        print("INFO: ✅ Vehicle armed")
    
    def taking_off(self):
        print("🔄 Taking off...")
        if self.vehicle is None:
            print(f"ERROR: ❌ Vehicle is not initialized")
            return
        
        print(f"INFO: Increasing throttle to: {self.taking_off_throttle + 100} µs")
        self.vehicle.channels.overrides['3'] = self.taking_off_throttle + 100

        while True:
            altitude = self.get_vehicle_altitude()

            if altitude is None:
                print("ERROR: ❌ Cannot get altitude from vehicle")
                self.vehicle.channels.overrides['3'] = self.taking_off_throttle
                return
        
            print(f"INFO: Altitude: {altitude:.1f} m")

            if altitude >= self.target_altitude * 0.95:
                print("INFO: ✅ Reached target altitude")
                break

            time.sleep(1)

        self.vehicle.channels.overrides['3'] = self.taking_off_throttle

    def get_vehicle_altitude(self) -> Optional[int]:
        if self.vehicle is None:
            print(f"ERROR: ❌ Vehicle is not initialized")
            return None
        return self.vehicle.location.global_relative_frame.alt
    
    def get_vehicle_vz(self) -> Optional[float]:
        if self.vehicle is None:
            print("ERROR: ❌ Vehicle is not initialized")
            return None
        return self.vehicle.velocity[2]

    def get_vehicle_current_location(self) -> Optional[LocationGlobal]:
        if self.vehicle is None:
            print("ERROR: ❌ Vehicle is not initialized")
            return None
        return self.vehicle.location.global_frame

    def get_distance_metres(self, aLocation1: LocationGlobal, aLocation2: LocationGlobal) -> Optional[float]:
        if aLocation1 is None:
            print("ERROR: ❌ Location 1 is None")
            return None
        if aLocation2 is None:
            print("ERROR: ❌ Location 2 is None")
            return None
    
        dlat = aLocation2.lat - aLocation1.lat
        dlon = aLocation2.lon - aLocation1.lon
        return math.sqrt((dlat * dlat) + (dlon * dlon)) * 1.113195e5

    def get_vehicle_yaw(self) -> Optional[LocationGlobal]:
        if self.vehicle is None:
            print("ERROR: ❌ Vehicle is not initialized")
            return None
        return self.vehicle.attitude.yaw

    def get_bearing(self, aLocation1: LocationGlobal, aLocation2: LocationGlobal) -> Optional[float]:
        """
        Returns the bearing between the two LocationGlobal objects passed as parameters.

        This method is an approximation, and may not be accurate over large distances and close to the
        earth's poles. It comes from the ArduPilot test code:
        https://github.com/diydrones/ardupilot/blob/master/Tools/autotest/common.py
        """

        if aLocation1 is None:
            print("ERROR: ❌ Location 1 is None")
            return None
        if aLocation2 is None:
            print("ERROR: ❌ Location 2 is None")
            return None
    
        off_x = aLocation2.lon - aLocation1.lon
        off_y = aLocation2.lat - aLocation1.lat
        bearing = 90.00 + math.atan2(-off_y, off_x) * 57.2957795
        if bearing < 0:
            bearing += 360.00
        return bearing

    def stabilizing_vertical_speed(self):
        print("🔄 Stabilizing vertical speed...")
        if self.vehicle is None:
            print(f"ERROR: ❌ Vehicle is not initialized")
            return

        self.hovering_throttle += self.vehicle.channels.overrides['3']

        prev_alt: int = 0    
        stable_start_time = None
        stable_time_count: int = 4
        sleep_timeout: int = 1

        while True:
            current_alt = self.get_vehicle_altitude()
            if current_alt is None:
                print("ERROR: ❌ Cannot get altitude from vehicle")
                break

            time.sleep(sleep_timeout)
            prev_alt = current_alt

            current_alt = self.get_vehicle_altitude()
            if current_alt is None:
                print("ERROR: ❌ Cannot get altitude from vehicle")
                break

            delta_alt = current_alt - prev_alt

            vz = self.get_vehicle_vz()
            if vz is None:
                print("ERROR: ❌ Cannot get vz from vehicle")
                break
            
            log_string: str = ""
            log_string += f"INFO: Current altitude: {current_alt:.2f} m,"
            log_string += f" Prev altitude: {prev_alt:.2f} m,"
            log_string += f" Delta (current - prev): {delta_alt:.2f} m"
            print(log_string)
            log_string: str = ""
            log_string += f"INFO: New hovering throttle: {self.hovering_throttle} µs,"
            log_string += f" Vertical speed: {vz:.2f} m/s"
            print(log_string)

            if abs(delta_alt) < 0.05:
                if stable_start_time is None:
                    stable_start_time = time.time()
                    print("INFO: Stability detected, starting timer...")
                else:
                    stable_time = time.time() - stable_start_time
                    print(f"INFO: Stable for {stable_time:.2f} sec")

                    if stable_time >= stable_time_count:
                        print(f"INFO: ✅ Altitude stabilized for {stable_time:.2f} seconds, stopping calibration...")
                        break
            else:
                if stable_start_time is not None:
                    print("INFO: ⚠️ Stability lost, resetting timer...")
                stable_start_time = None

            throttle_change = 0
            sleep_timeout = 1

            if delta_alt > 2:
                throttle_change = -(15)
                sleep_timeout = 5
            elif delta_alt > 1:
                throttle_change = -(10)
                sleep_timeout = 3
            elif delta_alt > 0.1:
                throttle_change = -(5)
                sleep_timeout = 1

            elif delta_alt < -(2):
                throttle_change = 15
                sleep_timeout = 5
            elif delta_alt < -(1):
                throttle_change = 10
                sleep_timeout = 3
            elif delta_alt < -(0.1):
                throttle_change = 5
                sleep_timeout = 1
            elif delta_alt < 0:
                throttle_change = 1
                sleep_timeout = 1

            self.hovering_throttle += throttle_change
            self.vehicle.channels.overrides['3'] = self.hovering_throttle

        print(f"INFO: ✅ Vertical speed stabilized at throttle {self.hovering_throttle} µs (vz = {vz:.2f} m/s)")

    def stabilize_to_target_altitude(self):
        print("🔄 Stabilizing to target altitude...")
        if self.vehicle is None:
            print(f"ERROR: ❌ Vehicle is not initialized")
            return

        prev_alt: int = 0    
        is_changed_throttle_down = 0
        is_changed_throttle_up = 0
        updating_throttle = self.hovering_throttle
        throttle_change = 5
        current_alt = 0

        while True:
            current_alt = self.get_vehicle_altitude()
            if current_alt is None:
                print("ERROR: ❌ Cannot get altitude from vehicle")
                break
            
            time.sleep(1)
            
            prev_alt = current_alt

            current_alt = self.get_vehicle_altitude()
            if current_alt is None:
                print("ERROR: ❌ Cannot get altitude from vehicle")
                break

            delta_alt = current_alt - prev_alt

            vz = self.get_vehicle_vz()
            if vz is None:
                print("ERROR: ❌ Cannot get vz from vehicle")
                break

            log_string: str = ""
            log_string += f"INFO: Current altitude: {current_alt:.2f} m,"
            log_string += f" Prev altitude: {prev_alt:.2f} m,"
            log_string += f" Delta (current - prev): {delta_alt:.2f} m"
            print(log_string)
            log_string: str = ""
            log_string += f"INFO: New throttle: {updating_throttle} µs,"
            log_string += f" Vertical speed: {vz:.2f} m/s"
            print(log_string)

            delta_target_alt = current_alt - self.target_altitude
            if delta_target_alt > 30:
                throttle_change = 40
            elif delta_target_alt > 20:
                throttle_change = 30
            elif delta_target_alt > 10:
                throttle_change = 20
            elif delta_target_alt > 5:
                throttle_change = 10
            else:
                throttle_change = 5

            if current_alt > self.target_altitude + 2:
                if is_changed_throttle_down == 0:
                    print("INFO: We are above target altitude and haven't started descending yet → starting descent")
                    updating_throttle -= throttle_change
                    is_changed_throttle_up = 0
                    is_changed_throttle_down = 1

                if is_changed_throttle_up == 1:
                    print("INFO: We were climbing but overshot the target → switching to descent")
                    updating_throttle -= throttle_change
                    is_changed_throttle_up = 0
                    is_changed_throttle_down = 1

            elif current_alt < self.target_altitude - 2:
                if is_changed_throttle_down == 1:
                    print("INFO: We were descending but went below target → switching to climb")
                    updating_throttle += throttle_change
                    is_changed_throttle_down = 0
                    is_changed_throttle_up = 1

                if is_changed_throttle_up == 0:
                    print("INFO: We are below target altitude and haven't started climbing yet → starting ascent")
                    updating_throttle += throttle_change
                    is_changed_throttle_down = 0
                    is_changed_throttle_up = 1

            else:
                self.vehicle.channels.overrides['3'] = updating_throttle
                is_changed_throttle_down = 0
                is_changed_throttle_up = 0
                break

            self.vehicle.channels.overrides['3'] = updating_throttle

        print(f"INFO: ✅ Altitude stabilized | target: {self.target_altitude:.2f} m | current: {current_alt:.2f} m")

    def rotating_to_target(self):
        print("🔄 Rotating towards target point...")
        if self.vehicle is None:
            print(f"ERROR: ❌ Vehicle is not initialized")
            return

        yaw_pwm = 1500

        while True:
            current_location = self.get_vehicle_current_location()
            if current_location is None:
                print("ERROR: ❌ Cannot get location from vehicle")
                break
        
            target_bearing = self.get_bearing(current_location, self.destination_point)
            if target_bearing is None:
                print("ERROR: ❌ Cannot calculate direction (bearing) to destination point")
                break

            current_yaw = self.get_vehicle_yaw()
            if current_yaw is None:
                print("ERROR: ❌ Cannot get yaw from vehicle")
                break

            current_yaw = math.degrees(current_yaw)
            if current_yaw < 0:
                current_yaw += 360

            error_yaw = target_bearing - current_yaw
            if error_yaw > 180:
                error_yaw -= 360
            elif error_yaw < -180:
                error_yaw += 360

            log_string: str = ""
            log_string += f"INFO: Yaw: {current_yaw:.2f} deg,"
            log_string += f" Yaw Error: {error_yaw:.2f} deg,"
            log_string += f" Yaw PWM: {yaw_pwm:.2f} µs"
            print(log_string)

            if abs(error_yaw) < 2:
                self.vehicle.channels.overrides['4'] = 1500
                print(f"INFO: ✅ Heading aligned | target: {target_bearing:.2f}°, current: {current_yaw:.2f}°, error: {error_yaw:.2f}°")
                break

            yaw_pwm = 1500 + (5 * error_yaw)
            yaw_pwm = max(1400, min(1600, yaw_pwm))
            self.vehicle.channels.overrides['4'] = int(yaw_pwm)

            time.sleep(0.1)

    def moving_to_target(self):
        print("🔄 Moving towards target point...")
        if self.vehicle is None:
            print(f"ERROR: ❌ Vehicle is not initialized")
            return
    
        pitch_pwm = 1500
        yaw_pwm = 1500
        prev_distance = None
        target_distance_value = 2

        while True:
            current_location = self.get_vehicle_current_location()
            if current_location is None:
                print("ERROR: ❌ Cannot get location from vehicle")
                break

            current_alt = self.get_vehicle_altitude()
            if current_alt is None:
                print("ERROR: ❌ Cannot get altitude from vehicle")
                break

            distance_to_target = self.get_distance_metres(current_location, self.destination_point)
            if distance_to_target is None:
                print("ERROR: ❌ Cannot calculate distance(m) to target")
                break

            if prev_distance is None:
                prev_distance = distance_to_target

            delta_distance = distance_to_target - prev_distance
            prev_distance = distance_to_target

            target_bearing = self.get_bearing(current_location, self.destination_point)
            if target_bearing is None:
                print("ERROR: ❌ Cannot calculate direction (bearing) to destination point")
                break

            current_yaw = self.get_vehicle_yaw()
            if current_yaw is None:
                print("ERROR: ❌ Cannot get yaw from vehicle")
                break

            current_yaw = math.degrees(current_yaw)
            if current_yaw < 0:
                current_yaw += 360

            error_yaw = target_bearing - current_yaw
            if error_yaw > 180:
                error_yaw -= 360
            elif error_yaw < -180:
                error_yaw += 360

            log_string: str = ""
            log_string += f"INFO: Distance to target: {distance_to_target:.2f} m,"
            log_string += f" Delta distance: {delta_distance:.2f} m,"
            # log_string += f" Yaw: {current_yaw:.2f} deg,"
            # log_string += f" Yaw Error: {error_yaw:.2f} deg,"
            # log_string += f" Yaw PWM: {yaw_pwm:.2f} µs"
            print(log_string)
            
            if abs(error_yaw) < 2:
                yaw_pwm = 1500
            else:
                yaw_pwm = 1500 + (8 * error_yaw)

            yaw_pwm = max(1400, min(1600, yaw_pwm))
            self.vehicle.channels.overrides['4'] = int(yaw_pwm)

            if distance_to_target > 100:
                pitch_pwm = 1350
            elif distance_to_target > 20:
                pitch_pwm = 1400
            elif distance_to_target > 10:
                pitch_pwm = 1430
            elif distance_to_target > target_distance_value:
                pitch_pwm = 1460
            else:
                pitch_pwm = 1500

            self.vehicle.channels.overrides['2'] = pitch_pwm

            alt_error = self.target_altitude - current_alt

            if distance_to_target < target_distance_value:
                throttle_adjust = 0
            else:
                throttle_adjust = alt_error * 2


            pitch_tilt = 1500 - pitch_pwm
            tilt_compensation = abs(pitch_tilt) * 0.15

            final_throttle = int(self.hovering_throttle + throttle_adjust + tilt_compensation)
            
            if distance_to_target < target_distance_value:
                # print("Info: Reached target!")
                current_alt = self.get_vehicle_altitude()
                if current_alt is None:
                    print("ERROR: ❌ Cannot get altitude from vehicle")
                    break

                vz = self.get_vehicle_vz()
                if vz is None:
                    print("ERROR: ❌ Cannot get vz from vehicle")
                    break

                if current_alt > 20:
                    target_vz = -2.5
                    Kp = 50
                elif current_alt > 10:
                    target_vz = -1.5
                    Kp = 60
                elif current_alt > 5:
                    target_vz = -0.8
                    Kp = 70
                elif current_alt > 2:
                    target_vz = -0.4
                    Kp = 90
                else:
                    target_vz = -0.25
                    Kp = 100

                error_vz = target_vz - vz
                descent_bias = -50

                vertical_correction  = error_vz * Kp + descent_bias
                final_throttle += vertical_correction
                final_throttle = int(max(1000, min(1800, final_throttle)))
            
            self.vehicle.channels.overrides['3'] = final_throttle

            print(f"INFO: Altitude: {current_alt:.1f} m, Throttle: {final_throttle}")

            if self.vehicle.location.global_relative_frame.alt < 2.0:
                self.vehicle.channels.overrides['2'] = 1500
                self.vehicle.channels.overrides['3'] = self.hovering_throttle
                self.vehicle.channels.overrides['4'] = 1500

                final_location = self.vehicle.location.global_relative_frame
                distance_to_target = self.get_distance_metres(final_location, self.destination_point)

                if distance_to_target is None:
                    print("ERROR: ❌ Cannot calculate distance(m) to target")
                else:
                    print(f"INFO: 📍 Final landing position error: {distance_to_target:.2f} meters")

                print("INFO: ✅ Landed")
                break

            time.sleep(0.2)

    def shut_down(self):
        print("🔄 Shutting down vehicle...")
        if self.vehicle is None:
            print(f"ERROR: ❌ Vehicle is not initialized")
            return

        self.vehicle.channels.overrides['3'] = 1000
        self.vehicle.channels.overrides = {}
        self.vehicle.armed = False

        self.vehicle.close()

        print("INFO: ✅ Vehicle shutdown completed successfully")


def main():
    target_altitude: float = 100
    destination_point: LocationGlobalRelative = LocationGlobalRelative(
        50.443326,
        30.448078,
        target_altitude
    )

    app = App(target_altitude, destination_point)
    app.run()

main()
