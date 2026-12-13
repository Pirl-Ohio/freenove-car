from gpiozero import DistanceSensor, PWMSoftwareFallback, DistanceSensorNoEcho
import threading
import warnings
import time

class Ultrasonic:
    def __init__(self, trigger_pin: int = 27, echo_pin: int = 22, max_distance: float = 3.0):
        # Initialize the Ultrasonic class and set up the distance sensor.
        warnings.filterwarnings("ignore", category = DistanceSensorNoEcho)
        warnings.filterwarnings("ignore", category = PWMSoftwareFallback)  # Ignore PWM software fallback warnings
        self.trigger_pin = trigger_pin  # Set the trigger pin number
        self.echo_pin = echo_pin        # Set the echo pin number
        self.max_distance = max_distance  # Set the maximum distance
        # pi-tv-hub: partial=True so a reading is available before the sensor's averaging queue fills (without it,
        # .distance blocks until it has a full set of echoes, forever if none come back, freezing whoever asked).
        self.sensor = DistanceSensor(echo=self.echo_pin, trigger=self.trigger_pin, max_distance=self.max_distance,
                                     partial=True)
        # A background reader keeps the latest distance; get_distance() never blocks.
        self.latest = None
        self.latest_at = 0.0
        self._stop = threading.Event()
        self._reader = threading.Thread(target=self._read_loop, daemon=True)
        self._reader.start()

    def _read_loop(self):
        while not self._stop.is_set():
            try:
                d = self.sensor.distance
                if d is not None:
                    self.latest, self.latest_at = round(float(d) * 100, 1), time.time()
            except Exception:
                pass
            self._stop.wait(0.06)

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
        # pi-tv-hub: the background reader's latest value; None if there's no fresh reading (sensor silent).
        if self.latest is None or time.time() - self.latest_at > 1.0:
            return None
        return self.latest

    def close(self):
        # Close the distance sensor.
        self._stop.set()
        self.sensor.close()  # Close the sensor to release resources

if __name__ == '__main__':
    # Initialize the Ultrasonic instance with default pin numbers and max distance
    with Ultrasonic() as ultrasonic:
        try:
            while True:
                distance = ultrasonic.get_distance()  # Get the distance measurement in centimeters
                if distance is not None:
                    print(f"Ultrasonic distance: {distance}cm")  # Print the distance measurement
                time.sleep(0.5)  # Wait for 0.5 seconds
        except KeyboardInterrupt:  # Handle keyboard interrupt (Ctrl+C)
            print("\nEnd of program")  # Print an end message