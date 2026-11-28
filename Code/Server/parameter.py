# -*- coding: utf-8 -*-
"""Parameter/hardware profile management (opiport).

Differences from the stock Freenove file:

* Board/Pi version detection now goes through ``hal.board`` (Allwinner A733 on
  an Orange Pi 4 Pro) instead of reading the Raspberry Pi device tree.
* The parameter file is resolved relative to this module when the process cwd
  has no ``params.json``, so the systemd unit works regardless of cwd.
* ``I2c_Bus``, ``GpioMap`` and ``Camera`` keys are added on first creation;
  existing files are **never clobbered** - missing keys are merged in.
* ``deal_with_param()`` only asks for the one human answer it needs
  (``Pcb_Version``) and auto-skips the prompt when stdin is not a TTY, so the
  headless server can boot unattended.
"""
import os
import sys
import json

# --- opiport path bootstrap -------------------------------------------------
_SERVER_DIR = os.path.dirname(os.path.abspath(__file__))
_ROOT_DIR = os.path.dirname(_SERVER_DIR)
if _ROOT_DIR not in sys.path:
    sys.path.insert(0, _ROOT_DIR)

from hal import get_board


def opi_gpio_map():
    """OPi 4 Pro (Allwinner A733) default GPIO line map.

    Placeholder line numbers until verified on hardware - see PORT_PLAN.md
    TODO(verify-on-hardware) and `gpiodetect`/`gpioinfo` on the board.
    """
    return {
        'buzzer': 7,
        'servo_power_gate': 4,
        'sonic_trig': 27,
        'sonic_echo': 22,
        'led_data': 10,
    }


def default_camera_config():
    return {
        'device': '/dev/video0',
        'preview_size': [640, 480],
        'stream_size': [400, 300],
        'hflip': False,
        'vflip': False,
    }


class ParameterManager:
    # Define the default parameter file name
    PARAM_FILE = 'params.json'

    def __init__(self):
        # Initialize the file path to the default parameter file
        self.file_path = self.resolve_path()
        if self.file_exists() == False or self.validate_params() == False:
            self.deal_with_param()

    def resolve_path(self, file_path=None):
        """params.json in cwd if present, else next to this module."""
        if file_path:
            return file_path
        env = os.environ.get('ROBOT_PARAMS')
        if env:
            return env
        if os.path.exists(self.PARAM_FILE):
            return self.PARAM_FILE
        return os.path.join(_SERVER_DIR, self.PARAM_FILE)

    def file_exists(self, file_path=None):
        # Check if the specified file exists
        file_path = file_path or self.file_path
        return os.path.exists(file_path)

    def validate_params(self, file_path=None):
        # Validate that the parameter file exists and contains valid parameters
        file_path = self.resolve_path(file_path)
        if not self.file_exists(file_path):
            return False
        try:
            with open(file_path, 'r') as file:
                params = json.load(file)
                # Check if required parameters are present and valid
                return ('Pcb_Version' in params and params['Pcb_Version'] in [1, 2]) and \
                       ('Pi_Version' in params and params['Pi_Version'] in [1, 2])
        except json.JSONDecodeError:
            print("Error decoding JSON file.")
            return False
        except Exception as e:
            print(f"Error reading file: {e}")
            return False

    def get_param(self, param_name, file_path=None):
        # Get the value of a specified parameter from the parameter file
        file_path = self.resolve_path(file_path)
        if self.validate_params(file_path):
            try:
                with open(file_path, 'r') as file:
                    params = json.load(file)
            except (OSError, ValueError) as error:
                print(f"[parameter] get_param could not read {file_path}: {error}")
                return None
            if isinstance(params, dict):
                return params.get(param_name)
        return None

    def set_param(self, param_name, value, file_path=None):
        # Set the value of a specified parameter in the parameter file
        file_path = self.resolve_path(file_path)
        params = {}
        if self.file_exists(file_path):
            try:
                with open(file_path, 'r') as file:
                    params = json.load(file)
            except (OSError, ValueError) as error:
                print(f"[parameter] set_param ignoring unreadable {file_path}: {error}")
                params = {}
            if not isinstance(params, dict):
                params = {}
        params[param_name] = value
        with open(file_path, 'w') as file:
            json.dump(params, file, indent=4)
        # print(f"{param_name} set to {value}")

    def delete_param_file(self, file_path=None):
        # Delete the specified parameter file
        file_path = self.resolve_path(file_path)
        if self.file_exists(file_path):
            os.remove(file_path)
            print(f"Deleted {file_path}")
        else:
            print(f"File {file_path} does not exist")

    def merge_defaults(self, file_path=None):
        """Add any missing OPi keys without touching existing values."""
        file_path = self.resolve_path(file_path)
        params = {}
        if self.file_exists(file_path):
            try:
                with open(file_path, 'r') as file:
                    params = json.load(file)
            except (OSError, ValueError) as error:
                # A corrupt/empty params.json must not crash startup; the
                # defaults below rebuild it without clobbering valid keys.
                print(f"[parameter] merge_defaults rebuilding unreadable "
                      f"{file_path}: {error}")
                params = {}
            if not isinstance(params, dict):
                params = {}
        changed = False
        defaults = {
            'Pcb_Version': 2,
            'Pi_Version': self.get_pi_version(),
            'I2c_Bus': 1,
            'GpioMap': opi_gpio_map(),
            'Camera': default_camera_config(),
        }
        for key, value in defaults.items():
            if key not in params:
                params[key] = value
                changed = True
        if changed:
            with open(file_path, 'w') as file:
                json.dump(params, file, indent=4)
        return params

    def create_param_file(self, file_path=None):
        # Create a parameter file and set default parameters
        file_path = self.resolve_path(file_path)
        default_params = {
            'Pcb_Version': 2,
            'Pi_Version': self.get_raspberry_pi_version(),
            'I2c_Bus': 1,
            'GpioMap': opi_gpio_map(),
            'Camera': default_camera_config(),
        }
        with open(file_path, 'w') as file:
            json.dump(default_params, file, indent=4)
        # print(f"Created {file_path} with default values")

    def board(self):
        """Return the hal BoardInfo (kind/model/soc/is_opi/is_pi)."""
        try:
            return get_board()
        except Exception as error:
            print(f"Board detection failed ({error}); assuming generic/unknown board.")
            return None

    def get_raspberry_pi_version(self):
        """Legacy name kept for led.py compatibility.

        Returns 1 on every non-Pi-5 board (OPi 4 Pro included) and 2 on a real
        Raspberry Pi 5. On the OPi this selects the SPI WS2812 path, which is
        what the port wants.
        """
        board = self.board()
        if board is None:
            return 1
        model = (getattr(board, 'model', '') or '')
        if getattr(board, 'is_pi', False) and 'Raspberry Pi 5' in model:
            return 2
        return 1

    def get_soc_version(self):
        """Human-readable SoC string for logs (e.g. 'Allwinner A733')."""
        board = self.board()
        if board is None:
            return 'unknown'
        return getattr(board, 'soc', None) or getattr(board, 'model', None) or 'unknown'

    def deal_with_param(self):
        # Main function to manage parameter file
        if not self.file_exists() or not self.validate_params():
            print(f"Parameter file {self.PARAM_FILE} does not exist or contains invalid parameters.")
            user_input_required = True
        else:
            if sys.stdin is not None and sys.stdin.isatty():
                user_choice = input("Do you want to re-enter the hardware versions? (yes/no): ").strip().lower()
                user_input_required = user_choice == 'yes'
            else:
                print("Non-interactive stdin: keeping existing hardware versions.")
                user_input_required = False

        if user_input_required:
            print("Please enter the hardware versions.")
            pcb_version = 2
            if sys.stdin is not None and sys.stdin.isatty():
                while True:
                    try:
                        pcb_version = int(input("Enter PCB Version (1 or 2): "))
                        if pcb_version in [1, 2]:
                            break
                        else:
                            print("Invalid PCB Version. Please enter 1 or 2.")
                    except ValueError:
                        print("Invalid input. Please enter a number.")
            else:
                print(f"Non-interactive stdin: defaulting PCB Version to {pcb_version}.")
            pi_version = self.get_raspberry_pi_version()
            if self.file_exists():
                self.merge_defaults()
                self.set_param('Pcb_Version', pcb_version)
                self.set_param('Pi_Version', pi_version)
            else:
                self.create_param_file()
                self.set_param('Pcb_Version', pcb_version)
                self.set_param('Pi_Version', pi_version)
            self.merge_defaults()
        else:
            # Self-heal a pre-port params.json (adds I2c_Bus/GpioMap/Camera).
            if self.file_exists():
                self.merge_defaults()
            print("Do not modify the hardware version. Skipping...")

    def get_pcb_version(self):
        # Get the PCB version from the parameter file
        return self.get_param('Pcb_Version')

    def get_pi_version(self):
        # Get the Raspberry Pi version from the parameter file
        return self.get_param('Pi_Version')

    def get_i2c_bus(self):
        """I2C bus number: params.json -> ROBOT_I2C_BUS -> 1."""
        value = self.get_param('I2c_Bus')
        if value is None:
            env = os.environ.get('ROBOT_I2C_BUS')
            if env:
                return int(env)
            return 1
        return int(value)

    def get_gpio_map(self):
        """GpioMap from params.json merged over the OPi defaults."""
        gpio_map = opi_gpio_map()
        value = self.get_param('GpioMap')
        if isinstance(value, dict):
            for key, item in value.items():
                if key in gpio_map and item is not None:
                    gpio_map[key] = item
        return gpio_map

    def get_camera_config(self):
        config = default_camera_config()
        value = self.get_param('Camera')
        if isinstance(value, dict):
            config.update(value)
        return config


if __name__ == '__main__':
    # Entry point of the script
    manager = ParameterManager()
    if manager.file_exists("params.json") and manager.validate_params("params.json"):
        pcb_version = manager.get_pcb_version()
        print(f"PCB Version: {pcb_version}.0")
        print(f"SoC is {manager.get_soc_version()} (board detected).")
    else:
        print("params.json missing or invalid; defaults would be written by the server.")