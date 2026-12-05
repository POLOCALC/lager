from lager.DataLoader import DataLoader
import argparse
import lager.parameters as params
import os

parser = argparse.ArgumentParser(description='Decode telemetry data',
                                 epilog='File names are relative to --data-folder; absolute paths are used as they are.')
parser.add_argument('--data-folder',
                    default=os.path.join(params.DATA_PATH, params.CURRENT_DATA_FOLDER),
                    help='Folder containing the data')
parser.add_argument('--uav-file', default=None,
                    help='UAV telemetry file (default: the UAV\'s standard file name, e.g. uav_telemetry.bin)')
parser.add_argument('--gimbal-file', default=None,
                    help='Gimbal telemetry file (default: the gimbal\'s standard file name, e.g. gimbal_telemetry.bin)')
parser.add_argument('--config-file', default=None,
                    help='YAML configuration file (default: the first .yaml/.yml file in the data folder)')
parser.add_argument('--output', default=None,
                    help=f'Decoded data file (default: {params.DECODED_DATA_FILENAME})')
parser.add_argument('--force-decode', default=False, action='store_true', help='Force decoding of data files')
parser.add_argument('--overwrite', default=False, action='store_true', help='Overwrite decoded data file if it already exists')

def main():
    args = parser.parse_args()
    data_folder = args.data_folder
    loader = DataLoader(data_folder,
                        uav_file=args.uav_file,
                        gimbal_file=args.gimbal_file,
                        config_file=args.config_file,
                        decoded_file=args.output)
    data = loader.get_data(force_decode=args.force_decode)

    # get the drone and gimbal data from the loaded data as pandas dataframes
    uav_data = data.get('uav')
    gimbal_data = data.get('gimbal')

    print("UAV data:")
    print(uav_data)
    print("Gimbal data:")
    print(gimbal_data)

    loader.save_data(data, force_overwrite=args.overwrite)

if __name__ == "__main__":
    main()
