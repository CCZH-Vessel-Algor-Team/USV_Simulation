"""Independent synthetic Gazebo sensor stream, used only by the guard test."""
import json
from pathlib import Path
import signal
import sys
import threading
import time

from gz.msgs10.fluid_pressure_pb2 import FluidPressure
from gz.msgs10.imu_pb2 import IMU
from gz.msgs10.magnetometer_pb2 import Magnetometer
from gz.msgs10.navsat_pb2 import NavSat
from gz.transport13 import Node


def main():
    control = Path(sys.argv[1])
    stop = threading.Event()
    signal.signal(signal.SIGINT, lambda *_: stop.set())
    signal.signal(signal.SIGTERM, lambda *_: stop.set())
    node = Node()
    publishers = {
        'gps': node.advertise('/test/gps', NavSat),
        'imu': node.advertise('/test/imu', IMU),
        'mag': node.advertise('/test/mag', Magnetometer),
        'baro': node.advertise('/test/baro', FluidPressure),
    }
    start = time.monotonic_ns()
    while not stop.is_set():
        flags = json.loads(control.read_text())
        if flags['sensors']:
            elapsed = time.monotonic_ns() - start
            gps = NavSat(latitude_deg=34.69212, longitude_deg=119.481403, altitude=0)
            imu = IMU()
            imu.linear_acceleration.z = 9.8
            imu.angular_velocity.z = 0
            mag = Magnetometer()
            mag.field_tesla.x, mag.field_tesla.z = 0.00002, -0.00004
            baro = FluidPressure(pressure=101325.0)
            for name, sample in (('gps', gps), ('mag', mag), ('baro', baro), ('imu', imu)):
                if name == 'mag' and not flags['mag']:
                    continue
                sample.header.stamp.sec = 1 + elapsed // 1_000_000_000
                sample.header.stamp.nsec = elapsed % 1_000_000_000
                publishers[name].publish(sample)
        stop.wait(0.025)


if __name__ == '__main__':
    main()
