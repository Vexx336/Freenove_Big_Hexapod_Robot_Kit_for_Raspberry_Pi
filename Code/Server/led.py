# -*-coding: utf-8 -*-
import time
from parameter import ParameterManager

try:
    # Orange Pi / WS2812-over-SPI backend (spidev). Optional: a board without
    # SPI enabled must not crash the server.
    from spi_ledpixel import Freenove_SPI_LedPixel
except Exception:  # ImportError if spidev/numpy missing
    Freenove_SPI_LedPixel = None

try:
    # Raspberry-Pi-only backend (rpi_ws281x / BCM PWM). Absent on the OPi and
    # only reachable for PCB v1.0 + Pi < 5, so a missing module must not crash
    # the server - is_support_led_function simply stays False.
    from rpi_ledpixel import Freenove_RPI_WS281X
except Exception:  # ImportError or a runtime failure inside the vendored lib
    Freenove_RPI_WS281X = None

class Led:
    def __init__(self):
        """Initialize the Led class and set up LED strip based on PCB and board version."""
        # Initialize the ParameterManager instance
        self.param = ParameterManager()
        # Get the PCB version from the parameter file
        self.pcb_version = self.param.get_pcb_version()
        # Board generation (1 = non-Pi-5 / Orange Pi, 2 = Raspberry Pi 5)
        self.pi_version = self.param.get_raspberry_pi_version()
        # Fail-safe: defined before any branch so callers never hit AttributeError
        self.is_support_led_function = False

        # Set up the LED strip based on PCB and board versions.
        # On the Orange Pi 4 Pro the WS2812 strip is driven over SPI MOSI
        # (spi_ledpixel / spidev); the rpi_ws281x path is Pi-only.
        if self.pcb_version == 1 and self.pi_version == 1:
            if Freenove_RPI_WS281X is None:
                print("rpi_ledpixel backend unavailable (not a Raspberry Pi); "
                      "LED function disabled for PCB v1.0.")
            else:
                self.strip = Freenove_RPI_WS281X(7, 255, 'RGB')
                self.is_support_led_function = True

        elif self.pcb_version == 2 and (self.pi_version == 1 or self.pi_version == 2):
            if Freenove_SPI_LedPixel is None:
                print("spi_ledpixel backend unavailable (spidev missing?); LED function disabled.")
            else:
                self.strip = Freenove_SPI_LedPixel(7, 255, 'GRB')
                self.is_support_led_function = True

        elif self.pcb_version == 1 and self.pi_version == 2:
            # Print an error message and disable LED function if unsupported combination
            print("PCB Version 1.0 is not supported on Raspberry PI 5.")
            self.is_support_led_function = False

        else:
            print("Unsupported PCB/board combination; LED function disabled.")
            self.is_support_led_function = False

        self.led_mode = '1'
        self.received_color = [20, 0, 0]

    def color_wipe(self, color, wait_ms=50):
        """Wipe color across display a pixel at a time."""
        for i in range(self.strip.get_led_count()):
            self.strip.set_led_rgb_data(i, color)
            self.strip.show()
            time.sleep(wait_ms / 1000.0)

    def wheel(self, pos):
        """Generate rainbow colors across 0-255 positions."""
        if pos < 0 or pos > 255:
            r = g = b = 0
        elif pos < 85:
            r = pos * 3
            g = 255 - pos * 3
            b = 0
        elif pos < 170:
            pos -= 85
            r = 255 - pos * 3
            g = 0
            b = pos * 3
        else:
            pos -= 170
            r = 0
            g = pos * 3
            b = 255 - pos * 3
        return [r, g, b]

    def rainbow(self, wait_ms=20, iterations=1):
        """Draw rainbow that fades across all pixels at once."""
        for j in range(256 * iterations):
            for i in range(self.strip.get_led_count()):
                self.strip.set_led_rgb_data(i, self.wheel((i + j) & 255))
            self.strip.show()
            time.sleep(wait_ms / 1000.0)

    def rainbow_cycle(self, wait_ms=20, iterations=1):
        """Draw rainbow that uniformly distributes itself across all pixels."""
        for j in range(256 * iterations):
            for i in range(self.strip.get_led_count()):
                self.strip.set_led_rgb_data(i, self.wheel((int(i * 256 / self.strip.get_led_count()) + j) & 255))
            self.strip.show()
            time.sleep(wait_ms / 1000.0)

    def theater_chase(self, color, wait_ms=50):
        """Movie theater light style chaser animation."""
        led_count = self.strip.get_led_count()
        for i in range(led_count):
            for q in range(3):
                self.strip.set_led_rgb_data((i + q * 4) % led_count, color)
            self.strip.show()
            time.sleep(wait_ms / 1000.0)
            for q in range(3):
                self.strip.set_led_rgb_data((i + q * 4) % led_count, [0, 0, 0])

    def led_index(self, index, r, g, b):
        change_color = [r, g, b]
        for i in range(8):
            if index & 0x01 == 1:
                self.strip.set_led_rgb_data(i, change_color)
            index = index >> 1
        self.strip.show()

    def process_light_command(self, data):
        """Process light commands to control LED behavior."""
        old_mode = self.led_mode
        if len(data) < 4:
            self.led_mode = data[1]
        else:
            for i in range(3):
                self.received_color[i] = int(data[i + 1])
        if self.led_mode == '0':
            self.color_wipe([0, 0, 0])
            self.led_mode = old_mode
        elif self.led_mode == '1':
            self.led_index(0x7f, self.received_color[0], self.received_color[1], self.received_color[2])
        elif self.led_mode == '2':
            while True:
                self.color_wipe([255, 0, 0])   # Red wipe
                self.color_wipe([0, 255, 0])   # Green wipe
                self.color_wipe([0, 0, 255])   # Blue wipe
        elif self.led_mode == '3':
            while True:
                self.theater_chase(self.received_color)
        elif self.led_mode == '4':
            while True:
                self.rainbow()
        elif self.led_mode == '5':
            while True:
                self.rainbow_cycle()

# Main program logic follows:
if __name__ == '__main__':
    print('Program is starting ... ')
    led = Led()
    try:
        print("color_wipe animation")
        led.color_wipe([255, 0, 0])  # Red wipe
        led.color_wipe([0, 255, 0])  # Green wipe
        led.color_wipe([0, 0, 255])  # Blue wipe
        print("rainbow animation")
        led.rainbow(wait_ms=5)
        print("rainbow_cycle animation")
        led.rainbow_cycle(wait_ms=5)
        led.color_wipe([0, 0, 0], 10)
    except KeyboardInterrupt:  # When 'Ctrl+C' is pressed, the child program destroy() will be executed.
        led.color_wipe([0, 0, 0], 10)
    finally:
        print("\nEnd of program")