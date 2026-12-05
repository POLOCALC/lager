import os
import yaml
import pickle

from lager.UAVs import DJI_M600, DJI_M400
from lager.Gimbals import Gremsy_T7
import lager.parameters as params

class DataLoader:

    def __init__(self, data_folder, uav_file=None, gimbal_file=None, config_file=None, decoded_file=None):
        """
        data_folder:  folder holding the telemetry files
        uav_file:     UAV telemetry file (default: the UAV's TELEMETRY_FILENAME)
        gimbal_file:  gimbal telemetry file (default: the gimbal's TELEMETRY_FILENAME)
        config_file:  YAML configuration (default: the first .yaml/.yml found in data_folder)
        decoded_file: pickle file for the decoded data (default: params.DECODED_DATA_FILENAME)
        File names are relative to data_folder; absolute paths are used as they are.
        """
        self.data_folder = data_folder
        self.uav_data_loader = None
        self.gimbal_data_loader = None
        self.decoded_file = decoded_file if decoded_file is not None else params.DECODED_DATA_FILENAME

        if config_file is not None:
            config_file = os.path.join(data_folder, config_file)
            if not os.path.isfile(config_file):
                raise ValueError(f"Configuration file not found: {config_file}")
        else:
            # look for a yaml configuration file in the data folder
            for file in sorted(os.listdir(data_folder)):
                if file.endswith('.yaml') or file.endswith('.yml'):
                    config_file = os.path.join(data_folder, file)
                    break

        if config_file is None:
            raise ValueError("No YAML configuration file found in the data folder")

        with open(config_file, 'r') as f:
            self.config = yaml.safe_load(f)
        print(f"Configuration loaded from {config_file}:")

        # check if the configuration contains a 'pointing_controller' key
        if 'pointing_controller' in self.config:
            if 'name' in self.config['pointing_controller']:
                print(f"  Pointing Controller: {self.config['pointing_controller']['name']}")
                if self.config['pointing_controller']['name'].lower() == 'lager':
                    configuration = self.config['pointing_controller']
            else:
                print("  Warning: 'name' key not found in 'pointing_controller' configuration")
                # exit the program if the pointing_controller name is not found
                raise ValueError("No 'name' key found in 'pointing_controller' configuration")
        else:
            print("  No 'pointing_controller' key not found in configuration")
            # exit the program if the pointing_controller key is not found
            raise ValueError("No 'pointing_controller' key found in configuration")

        # check if the configuration contains drone key
        if 'uav' in configuration:
            if 'name' in configuration['uav']:
                print(f"  UAV: {configuration['uav']['name']}")

                if configuration['uav']['name'] == 'DJI M600':
                    self.uav_data_loader = DJI_M600.DataLoader(data_folder, uav_file)
                elif configuration['uav']['name'] == 'DJI M400':
                    self.uav_data_loader = DJI_M400.DataLoader(data_folder, uav_file)
            else:
                print("  Warning: 'name' key not found in 'uav' configuration")
        else:
            print("  No 'uav' key not found in configuration")


        # check if the configuration contains gimbal key
        if 'gimbal' in configuration:
            if 'name' in configuration['gimbal']:
                print(f"  Gimbal: {configuration['gimbal']['name']}")

                if configuration['gimbal']['name'] == 'Gremsy T7':
                    self.gimbal_data_loader = Gremsy_T7.DataLoader(data_folder, gimbal_file)
            else:
                print("  Warning: 'name' key not found in 'gimbal' configuration")
        else:
            print("  No 'gimbal' key not found in configuration")


    def get_data(self, force_decode=False):
        # check if the decoded data file already exists, if so load it and return it
        path_to_decoded_file = os.path.join(self.data_folder, self.decoded_file)
        if os.path.exists(path_to_decoded_file) and not force_decode:
            try:
                with open(path_to_decoded_file, 'rb') as f:
                    data = pickle.load(f)
                print(f"Decoded data already exists and is loaded from {path_to_decoded_file}")
                print(f"To force re-decoding the raw data, set force_decode=True when calling get_data()")
                return data
            except Exception as e:
                print(f"Error loading decoded data from {path_to_decoded_file}: {e}")
                # if there is an error loading the decoded data, we will try to load the raw data and decode it again
                pass

        data = {}

        if self.uav_data_loader is not None:
            data['uav'] = self.uav_data_loader.get_data()

        if self.gimbal_data_loader is not None:
            data['gimbal'] = self.gimbal_data_loader.get_data()

        return data
    
    def save_data(self, data, force_overwrite=False):
        """
        Save telemetry data to a binary file in the data folder.
        """
        # check if the decoded data file already exists, if so print a warning that it will be overwritten
        path_to_decoded_file = os.path.join(self.data_folder, self.decoded_file)
        if os.path.exists(path_to_decoded_file):
            print(f"Warning: Decoded data file already exists at {path_to_decoded_file}.")
            if not force_overwrite:
                print(f"To overwrite it, set force_overwrite=True when calling save_data()")
                return

        path_to_file = os.path.join(self.data_folder, self.decoded_file)

        try:
            with open(path_to_file, 'wb') as f:
                pickle.dump(data, f)
            print(f"Parsed data saved to {path_to_file}")
        except Exception as e:
            print(f"Error saving parsed data to {path_to_file}: {e}")