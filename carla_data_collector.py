import carla
import random
import time
import datetime
import os
import math

# --- Configuration ---
# You can change these to organize your generated data
MOTION_CATEGORY = "carla_scenarios"
SCENARIO_NAME = "straight_drive_01"
SENSOR_TICK_RATE = 0.1  # seconds (10 Hz) for GPS, 0.01 (100Hz) for IMU/Odo is recommended

# --- Create output directory ---
OUTPUT_DIRECTORY = os.path.join('carla_sensor_data', MOTION_CATEGORY, SCENARIO_NAME)
if not os.path.exists(OUTPUT_DIRECTORY):
    os.makedirs(OUTPUT_DIRECTORY)

# --- Sensor Data Buffers ---
gnss_data = []
accel_data = []
gyro_data = []
odo_data = []
imu_timestamps = []
gps_timestamps = []

def gnss_callback(data, vehicle):
    """Callback function for GNSS sensor."""
    velocity = vehicle.get_velocity()
    # Transform velocity from CARLA's frame (Right-handed, X-East, Y-North, Z-Up)
    # to the required NED (North-East-Down) frame.
    v_north = velocity.y
    v_east = velocity.x
    v_down = -velocity.z

    entry = f"{data.latitude},{data.longitude},{data.altitude},{v_north},{v_east},{v_down}"
    gnss_data.append(entry)
    gps_timestamps.append(data.timestamp)
    print(f"GNSS: {entry}")

def imu_callback(data, vehicle):
    """Callback function for IMU sensor."""
    # Accelerometer data (m/s^2)
    accel_entry = f"{data.accelerometer.x},{data.accelerometer.y},{data.accelerometer.z}"
    accel_data.append(accel_entry)

    # Gyroscope data (convert from rad/s to deg/s)
    gyro_entry = f"{math.degrees(data.gyroscope.x)},{math.degrees(data.gyroscope.y)},{math.degrees(data.gyroscope.z)}"
    gyro_data.append(gyro_entry)

    # Odometry data (vehicle speed in m/s)
    velocity = vehicle.get_velocity()
    speed = math.sqrt(velocity.x**2 + velocity.y**2 + velocity.z**2)
    odo_data.append(f"{speed}")

    # Timestamp for IMU and Odometry
    imu_timestamps.append(data.timestamp)
    print(f"IMU: {accel_entry}, Gyro: {gyro_entry}, Odo: {speed}")

def save_all_data():
    """Saves all buffered data to files in the required format."""
    # --- Save GPS Data ---
    with open(os.path.join(OUTPUT_DIRECTORY, "gps-0.csv"), "w") as f:
        f.write("gps_lat (deg),gps_lon (deg),gps_alt (m),gps_vN (m/s),gps_vE (m/s),gps_vD (m/s)\n")
        for line in gnss_data:
            f.write(line + "\n")
    with open(os.path.join(OUTPUT_DIRECTORY, "gps_time.csv"), "w") as f:
        f.write("timestamp\n")
        for ts in gps_timestamps:
            f.write(f"{ts}\n")

    # --- Save IMU Data ---
    with open(os.path.join(OUTPUT_DIRECTORY, "accel-0.csv"), "w") as f:
        f.write("accel_x (m/s^2),accel_y (m/s^2),accel_z (m/s^2)\n")
        for line in accel_data:
            f.write(line + "\n")
    with open(os.path.join(OUTPUT_DIRECTORY, "gyro-0.csv"), "w") as f:
        f.write("gyro_x (deg/s),gyro_y (deg/s),gyro_z (deg/s)\n")
        for line in gyro_data:
            f.write(line + "\n")
    with open(os.path.join(OUTPUT_DIRECTORY, "time.csv"), "w") as f:
        f.write("timestamp\n")
        for ts in imu_timestamps:
            f.write(f"{ts}\n")

    # --- Save Odometry Data ---
    with open(os.path.join(OUTPUT_DIRECTORY, "odo-0.csv"), "w") as f:
        f.write("odo (m/s)\n")
        for line in odo_data:
            f.write(line + "\n")

    print(f"\nAll data saved to {OUTPUT_DIRECTORY}!")

def main():
    actor_list = []
    try:
        client = carla.Client('localhost', 2000)
        client.set_timeout(10.0)
        world = client.get_world()

        blueprint_library = world.get_blueprint_library()
        ego_vehicle_bp = random.choice(blueprint_library.filter('vehicle.tesla.model3'))

        transform = random.choice(world.get_map().get_spawn_points())
        ego_vehicle = world.spawn_actor(ego_vehicle_bp, transform)
        actor_list.append(ego_vehicle)

        spectator = world.get_spectator()
        spectator.set_transform(carla.Transform(transform.location + carla.Location(z=50), carla.Rotation(pitch=-90)))

        # --- Attach Sensors ---
        # GNSS
        gnss_bp = blueprint_library.find('sensor.other.gnss')
        gnss_bp.set_attribute('sensor_tick', str(SENSOR_TICK_RATE))
        gnss_sensor = world.spawn_actor(gnss_bp, carla.Transform(carla.Location(x=0.0, z=2.0)), attach_to=ego_vehicle)
        gnss_sensor.listen(lambda data: gnss_callback(data, ego_vehicle))
        actor_list.append(gnss_sensor)

        # IMU (used for both accel and gyro)
        imu_bp = blueprint_library.find('sensor.other.imu')
        imu_bp.set_attribute('sensor_tick', '0.01') # Higher frequency for IMU is common
        imu_sensor = world.spawn_actor(imu_bp, carla.Transform(carla.Location(x=0.0, z=2.0)), attach_to=ego_vehicle)
        imu_sensor.listen(lambda data: imu_callback(data, ego_vehicle))
        actor_list.append(imu_sensor)

        print('All sensors attached and listening. Running for 30 seconds...')

        # --- Drive the vehicle ---
        ego_vehicle.set_autopilot(True)
        time.sleep(30)

    finally:
        print('Simulation complete. Cleaning up...')
        client.apply_batch([carla.command.DestroyActor(x) for x in actor_list])
        save_all_data()

if __name__ == '__main__':
    main()
