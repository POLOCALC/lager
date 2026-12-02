import logging
import math
import threading
import pymap3d as pm

logger = logging.getLogger(__name__)

class POI():
    def __init__(self, name, latitude, longitude, altitude, max_distance, roll_deg=0, max_az_offset=0, forward_heading=True):
        self.name = name
        self.latitude = latitude
        self.longitude = longitude
        self.altitude = altitude
        self.max_distance = max_distance
        self.roll_deg = roll_deg
        self.max_az_offset = max_az_offset
        #correct eventual typos on the safety limit
        if self.max_az_offset<0:
            logger.warning(f"POI {self.name}: max_az_offset {max_az_offset}° is negative; using 0°")
            self.max_az_offset = 0
        elif self.max_az_offset > 30:
            logger.warning(f"POI {self.name}: max_az_offset {max_az_offset}° is above 30°; using 30°")
            self.max_az_offset = 30
        self.forward_heading = forward_heading
        self.current_distance = None
        self.is_tracking = False
        self.tracking_thread = None
        self._stop_tracking_event = threading.Event()
        self.poi_ecef = pm.geodetic2ecef(self.latitude, self.longitude, self.altitude)

    def get_coordinates(self):
        return (self.latitude, self.longitude, self.altitude)
    
    def start_tracking(self, gimbal, uav=None, gnss_source=None):
        logger.info(f"Starting tracking of POI: {self.name}")
        self._stop_tracking_event.clear()
        self.is_tracking = True
        if gnss_source is not None:
            # position from the gnss source, yaw (if needed) from the uav
            logger.info(f"Tracking POI {self.name} using GNSS source telemetry")
            self.tracking_thread = threading.Thread(target=self._track_poi_using_gnss_source, args=(gnss_source, gimbal, uav), daemon=True)
        elif uav is not None:
            logger.info(f"Tracking POI {self.name} using UAV telemetry")
            self.tracking_thread = threading.Thread(target=self._track_poi_using_uav, args=(uav, gimbal), daemon=True)
        self.tracking_thread.start()

    def _track_poi_using_uav(self, uav, gimbal):
        while not self._stop_tracking_event.is_set():
            uav_attitude = uav.telemetry_state.get_attitude()
            uav_lat = uav_attitude.get('latitude')
            uav_lon = uav_attitude.get('longitude')
            uav_alt = uav_attitude.get('altitude')
            uav_heading = uav_attitude.get('heading')
            uav_pitch = uav_attitude.get('pitch')
            uav_roll = uav_attitude.get('roll')
            uav_yaw = uav_attitude.get('yaw')

            if None in [uav_lat, uav_lon, uav_alt, uav_heading, uav_pitch, uav_roll, uav_yaw]:
                logger.warning(f"Missing UAV telemetry data. Cannot track POI {self.name}.")
                self._stop_tracking_event.wait(timeout=1)
                continue

            self.current_distance = self.distance(uav_lat, uav_lon, uav_alt)
            if self.current_distance > self.max_distance:
                logger.warning(f"POI {self.name} is out of range (distance: {self.current_distance:.2f} m). Not tracking.")
                self.is_tracking = False
                # wait up to 5 s but wake immediately if stop() is called
                self._stop_tracking_event.wait(timeout=5)
                continue
            else:
                self.is_tracking = True

                # compute the POI line of sight from the uav and POI world coordinates
                az, el, rng = pm.geodetic2aer(self.latitude, self.longitude, self.altitude,
                                              uav_lat, uav_lon, uav_alt,
                                              deg=True)

                # azimuth of the POI relative to the gimbal yaw reference
                if self.forward_heading:
                    az_rel = 0.0
                else:
                    #compute the angle to the poi and wrap it in the -180° ->180° range
                    az_rel = (az -uav_yaw +180 )%360 -180

                    #keep the gimbal always within a certain angle range
                    if az_rel > self.max_az_offset:
                        az_rel = self.max_az_offset
                    elif az_rel < -self.max_az_offset:
                        az_rel = -self.max_az_offset

                # convert line of sight and image rotation into motor angles (yaw -> roll -> pitch)
                gimbal_yaw, gimbal_pitch, gimbal_roll = self.los_to_gimbal_angles(az_rel, el, self.roll_deg)

                # set the gimbal orientation to point at the POI
                gimbal.goto(yaw=gimbal_yaw, pitch=gimbal_pitch, roll=gimbal_roll, wait=False)

                self._stop_tracking_event.wait(timeout=0.083)  # update at ~12 Hz

    def _track_poi_using_gnss_source(self, gnss_source, gimbal, uav=None):
        while not self._stop_tracking_event.is_set():
            lat = gnss_source.get('latitude')
            lon = gnss_source.get('longitude')
            alt = gnss_source.get('altitude')

            if None in [lat, lon, alt]:
                logger.warning(f"Missing positioning data. Cannot track POI {self.name}.")
                self._stop_tracking_event.wait(timeout=1)
                continue

            self.current_distance = self.distance(lat, lon, alt)
            if self.current_distance > self.max_distance:
                logger.warning(f"POI {self.name} is out of range (distance: {self.current_distance:.2f} m). Not tracking.")
                self.is_tracking = False
                # wait up to 5 s but wake immediately if stop() is called
                self._stop_tracking_event.wait(timeout=5)
                continue
            else:
                self.is_tracking = True

                # compute the POI line of sight from the gnss source and POI world coordinates
                az, el, rng = pm.geodetic2aer(self.latitude, self.longitude, self.altitude,
                                              lat, lon, alt,
                                              deg=True)

                # azimuth of the POI relative to the gimbal yaw reference
                uav_yaw = uav.telemetry_state.get_attitude().get('yaw') if uav is not None else None
                if self.forward_heading or uav_yaw is None:
                    az_rel = 0.0
                else:
                    #compute the angle to the poi and wrap it in the -180° ->180° range
                    az_rel = (az -uav_yaw +180 )%360 -180

                    #keep the gimbal always within a certain angle range
                    if az_rel > self.max_az_offset:
                        az_rel = self.max_az_offset
                    elif az_rel < -self.max_az_offset:
                        az_rel = -self.max_az_offset

                # convert line of sight and image rotation into motor angles (yaw -> roll -> pitch)
                gimbal_yaw, gimbal_pitch, gimbal_roll = self.los_to_gimbal_angles(az_rel, el, self.roll_deg)

                # set the gimbal orientation to point at the POI
                gimbal.goto(yaw=gimbal_yaw, pitch=gimbal_pitch, roll=gimbal_roll, wait=False)

                self._stop_tracking_event.wait(timeout=0.1)  # update at ~10 Hz

    @staticmethod
    def los_to_gimbal_angles(az_deg, el_deg, image_roll_deg):
        """
        Convert a line of sight and an image rotation into gimbal motor angles.

        The gimbal motors are mounted (from drone to payload) yaw -> roll -> pitch, so the
        image rotation about the line of sight is split between the roll and yaw motors,
        and the pitch is adjusted to keep the line of sight on the POI.

        Parameters:
        -----------
            az_deg : float
                Azimuth of the POI relative to the gimbal yaw reference [deg].
            el_deg : float
                Elevation of the POI, positive up [deg].
            image_roll_deg : float
                Rotation of the image about the line of sight [deg]. Keep within +-90 deg.

        Returns:
        --------
            (yaw, pitch, roll) : tuple of float
                Gimbal motor angles [deg].
        """
        a = math.radians(az_deg)
        e = math.radians(el_deg)
        r = math.radians(image_roll_deg)
        roll = math.asin(math.cos(e) * math.sin(r))
        pitch = math.atan2(math.sin(e), math.cos(e) * math.cos(r))
        # motor convention: +yaw turns right (clockwise seen from above), +roll lowers the right side
        yaw = a - math.atan2(math.sin(e) * math.sin(r), math.cos(r))
        return math.degrees(yaw), math.degrees(pitch), math.degrees(roll)

    def stop_tracking(self):
        logger.info(f"Stopping tracking of POI: {self.name}")
        self.is_tracking = False
        self._stop_tracking_event.set()  # wakes any wait() in the tracking loop immediately
        if self.tracking_thread:
            self.tracking_thread.join()
            self.tracking_thread = None
            logger.info(f"Tracking of POI {self.name} stopped.")

    def distance(self, uav_lat, uav_lon, uav_alt):
        # calculate distance between uav and POI using pymap3d
        uav_ecef = pm.geodetic2ecef(uav_lat, uav_lon, uav_alt)
        distance = ((self.poi_ecef[0] - uav_ecef[0]) ** 2 + (self.poi_ecef[1] - uav_ecef[1]) ** 2 + (self.poi_ecef[2] - uav_ecef[2]) ** 2) ** 0.5
        return distance
    
    def get_data(self):
        return {
            'name': self.name,
            'latitude': self.latitude,
            'longitude': self.longitude,
            'altitude': self.altitude,
            'max_distance': self.max_distance,
            'roll_deg': self.roll_deg,
            'current_distance': self.current_distance,
            'is_tracking': self.is_tracking
        }