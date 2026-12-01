import os
import sys
import time

# --- opiport path bootstrap (hal/ sits next to server/) ---------------------
_SERVER_DIR = os.path.dirname(os.path.abspath(__file__))
_ROOT_DIR = os.path.dirname(_SERVER_DIR)
if _ROOT_DIR not in sys.path:
    sys.path.insert(0, _ROOT_DIR)

from hal import make_gpio_out, gpio_map

class Buzzer:
    def __init__(self):
        """Initialize the Buzzer class."""
        # Pin comes from GpioMap (params.json over OPi defaults), not BCM 17.
        self.PIN = gpio_map()['buzzer']
        self.buzzer_pin = make_gpio_out(self.PIN)

    def set_state(self, state: bool) -> None:
        """Set the state of the buzzer."""
        self.buzzer_pin.on() if state else self.buzzer_pin.off()

    def close(self) -> None:
        """Close the buzzer pin."""
        self.buzzer_pin.close()

if __name__ == '__main__':
    try:
        buzzer = Buzzer()
        buzzer.set_state(True)
        time.sleep(3)
        buzzer.set_state(False)
    finally:
        buzzer.close()