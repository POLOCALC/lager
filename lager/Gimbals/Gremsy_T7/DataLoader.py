import pickle
import os
from pandas import DataFrame

import lager.Gimbals.Gremsy_T7.parameters as params

class DataLoader:
    def __init__(self, data_folder, filename=None):
        self.data_folder = data_folder
        # telemetry file name (relative to data_folder) or absolute path; defaults to params.TELEMETRY_FILENAME
        self.filename = filename if filename is not None else params.TELEMETRY_FILENAME


    def load_raw_data(self, filename=None):
        if filename is None:
            filename = self.filename
        path_to_file = os.path.join(self.data_folder, filename)

        try:
            # read until the end of the file to load all telemetry data
            with open(path_to_file, 'rb') as f:
                data = []
                while True:
                    try:
                        data.append(pickle.load(f))
                    except EOFError:
                        break
                    except Exception as e:
                        # handles corrupted or partially-written pickle entries
                        # (e.g. invalid load key '\x00' from a mid-write crash)
                        print(f"Warning: corrupted entry in {path_to_file}, stopping read: {e}")
                        break
        except FileNotFoundError:
            print(f"File not found: {path_to_file}")
            return None
        except Exception as e:
            print(f"Error loading telemetry data from {path_to_file}: {e}")
            return None
        
        # flatten the list of lists into a single list of dictionaries
        if isinstance(data, list) and all(isinstance(item, list) for item in data):
            data = [item for sublist in data for item in sublist]
        
        print(f"Telemetry data loaded from {path_to_file}. Found {len(data)} entries.")
        return data
    

    def parse_raw_data(self, raw_data):
        # raw data is a list of dictionaries with different commands keywords and telemetry data
        df_line = []
        for item in raw_data:
            line = {'timestamp': item['timestamp'], 
                    'keyword': item['keyword']}
            line.update(item['data'])
            df_line.append(line)

        df = DataFrame(df_line)

        return df

    def get_data(self):
        raw_data = self.load_raw_data()
        if raw_data is None:
            return None
        
        data = self.parse_raw_data(raw_data)

        return data
