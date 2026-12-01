import os
import sys
import time

# --- opiport path bootstrap (hal/ sits next to server/) ---------------------
_SERVER_DIR = os.path.dirname(os.path.abspath(__file__))
_ROOT_DIR = os.path.dirname(_SERVER_DIR)
if _ROOT_DIR not in sys.path:
    sys.path.insert(0, _ROOT_DIR)

from hal import make_distance_sensor, gpio_map

class Ultrasonic:
    def __init__(self, trigger_pin: int = None, echo_pin: int = None, max_distance: float = 3.0):
        # Trigger/echo default to the GpioMap entries (params.json over OPi
        # defaults) instead of BCM 27/22; both can still be overridden.
        pins = gpio_map()
        self.trigger_pin = trigger_pin if trigger_pin is not None else pins['sonic_trig']
        self.echo_pin = echo_pin if echo_pin is not None else pins['sonic_echo']
        self.max_distance = max_distance
        # HC-SR04 via libgpiod; .distance is in metres (stock sensor contract).
        self.sensor = make_distance_sensor(self.trigger_pin, self.echo_pin, self.max_distance)

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc_value, traceback):
        self.close()

    def get_distance(self) -> float:
        """
        Get the distance measurement from the ultrasonic sensor.

        Returns:
        float: The distance measurement in centimeters, rounded to one decimal place.
        """
        try:
            distance = self.sensor.distance
            if distance is None:
                return None
            return round(float(distance * 100), 1)
        except RuntimeWarning as e:
            print(f"Warning: {e}")
            return None

    def close(self):
        # Close the distance sensor.
        self.sensor.close()

if __name__ == '__main__':
    with Ultrasonic() as ultrasonic:
        try:
            while True:
                distance = ultrasonic.get_distance()
                if distance is not None:
                    print(f"Ultrasonic distance: {distance}cm")
                time.sleep(0.5)
        except KeyboardInterrupt:
            print("\nEnd of program")