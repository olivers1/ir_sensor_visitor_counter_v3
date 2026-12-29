import os
import time
import busio
import digitalio
import board
import adafruit_mcp3xxx.mcp3008 as MCP
from adafruit_mcp3xxx.analog_in import AnalogIn
import pwmio
from enum import Enum
import numpy as np
import logging
from logging.handlers import RotatingFileHandler
import mariadb
import json
import threading
import collections
from secrets import db_user, db_password, db_name

# Version (vMAJOR.MINOR): MAJOR for new or changed functions, MINOR for small adjustments.
# v1.0  2026-12-21  the version as it was before version numbering
# v1.1  2026-12-21  the IR sensors' current state (free/blocked) is written to the table sensor_status
#                   (own thread, every change + every 5 s) so that the web page can show it live
# v1.2  2026-12-21  "movement" renamed to "moving" (MovingDirection, identified_moving_direction,
#                   _detect_moving_direction); the database column is now observations.moving_direction
# v1.2.1 2026-12-29 sampling raised from 12 to 50 Hz; the stable-state time is set in seconds (debounce_time) and the
#                   per-sample debug lines are only written while a sensor is blocked or a passage is being logged
# v1.2.2 2026-12-29 observations are not lost when the database is down: ObservationWriter saves them to PENDING_FILE and
#                   retries until they are written, also after a restart. Errors in the evaluation are logged
# v1.2.3 2026-12-29 rotated debug logs are named debug_1.log, debug_2.log, ... instead of debug.log.1, debug.log.2, ...
# v1.2.4 2026-12-29 debug.log is only written when two ENTRY or two EXIT are stored in a row: the debug lines are kept in
#                   memory (DebugBuffer) and the lines from both passages and everything in between are then written
# v1.2.5 2026-12-29 DebugBuffer: when two ENTRY or two EXIT are detected in a row, the debug lines from 3 min before the
#                   detection until 1 min after the sensors became free are written to debug.log, then it is emptied
VERSION = "v1.2.5"


# IO-pin setup for IR-leds with pwm output signal
ir_led0_pwm = pwmio.PWMOut(board.D14, frequency=38000, duty_cycle=32768)   # 50% duty cycle = 65535 / 2 = 32768
ir_led1_pwm = pwmio.PWMOut(board.D15, frequency=38000, duty_cycle=32768)

# SPI setup
spi = busio.SPI(clock=board.SCK, MISO=board.MISO, MOSI=board.MOSI)  # create the spi bus
cs = digitalio.DigitalInOut(board.D8)   # create the cs (chip select)
mcp = MCP.MCP3008(spi, cs)  # create the mcp object

# setup logging to files
filename_debug = "/var/log/cat_observer_app/debug.log"  #"debug.log"
filename_info = "/var/log/cat_observer_app/info.log"    #"info.log"
PENDING_FILE = "/var/log/cat_observer_app/pending_observations.json"    # observations not yet written to the database
# logging handlers
console = logging.StreamHandler()
console.setLevel(logging.INFO)     # set the log level which is printed to terminal output

#file_handler_debug = logging.FileHandler(filename_debug, mode='w', encoding='utf-8')
file_handler_debug = RotatingFileHandler(
    filename_debug,
    mode="w",              # overwrite after rotation
    maxBytes= 5 * 1024 * 1024,  # 5 MB
    backupCount=5,         # keep 5 old file
    encoding="utf-8"
)
file_handler_debug.setLevel(logging.DEBUG)

def numbered_log_name(name):
    """Name of a rotated log file: .../debug.log.1 -> .../debug_1.log"""
    path, number = name.rsplit(".", 1)
    root, ext = os.path.splitext(path)
    return f"{root}_{number}{ext}"

file_handler_debug.namer = numbered_log_name
file_handler_debug.setFormatter(logging.Formatter("%(message)s"))   # the lines from DebugBuffer are already formatted

class DebugBuffer(logging.Handler):
    """
    Keeps the log lines (all levels) from the last seconds_before in memory. start_event() is called when two ENTRY or
    two EXIT in a row are detected: from then on nothing is dropped, and when both sensors have been free for
    seconds_after everything is written to debug.log and the buffer is emptied.
    """
    def __init__(self, file_handler, seconds_before=180, seconds_after=60, max_lines=100000):
        super().__init__(logging.DEBUG)
        self.file_handler = file_handler
        self.seconds_before = seconds_before
        self.seconds_after = seconds_after
        self.max_lines = max_lines          # a sensor that stays blocked (about 7 min): write what has been saved so far
        self.lines = collections.deque()    # the buffer: (time in s, formatted line)
        self.event_titles = []              # detected events that are not written yet
        self.last_blocked = time.monotonic()    # when a sensor was last blocked

    def emit(self, record):
        self.lines.append((record.created, self.format(record)))
        if not self.event_titles:
            self._drop_old(record.created)

    def _drop_old(self, now):
        while self.lines and (self.lines[0][0] < now - self.seconds_before or len(self.lines) > self.max_lines):
            self.lines.popleft()

    def sensor_blocked(self):
        """Called for every readout where a sensor is blocked."""
        self.last_blocked = time.monotonic()

    def start_event(self, title):
        with self.lock:
            if not self.event_titles:
                self._drop_old(time.time())
                # own thread, so that writing the file never delays the sensor readout
                threading.Thread(target=self._finish_event, name="debug-buffer", daemon=True).start()
            self.event_titles.append(title)     # an event during the wait is written together with the first one

    def _finish_event(self):
        while time.monotonic() - self.last_blocked < self.seconds_after and len(self.lines) < self.max_lines:
            time.sleep(0.5)
        with self.lock:     # the same lock as emit(): no lines are added meanwhile
            titles, lines = self.event_titles, [line for _, line in self.lines]
            self.event_titles = []
            self.lines.clear()
        text = "\n".join([f"===== {title} =====" for title in titles] + lines + ["===== end =====", ""])
        # one single record, so that an event is never split between two files by the rotation
        self.file_handler.handle(logging.LogRecord("debug", logging.DEBUG, "", 0, text, None, None))
        logging.info("%d debug lines written to debug.log (%s)", len(lines), ", ".join(titles))

debug_buffer = DebugBuffer(file_handler_debug)


file_handler_info = RotatingFileHandler(
    filename_info,
    mode='w',                  # overwrite after rotation
    maxBytes=5 * 1024 * 1024,  # 5 MB max
    backupCount=1,             # keep 1 old files
    encoding='utf-8'
)
file_handler_info.setLevel(logging.INFO)
# logging config
logging.basicConfig(
    level=logging.DEBUG, handlers=[console, debug_buffer, file_handler_info],
    style="{",
    format="{asctime} - {funcName} - {levelname}: {message}",
    )

class SensorTrigState(Enum):
    NO_TRIG = 0
    TRIG = 1
    UNKNOWN = 2


class SensorSample:
    def __init__(self):
        self.value: int = 0
        self.timestamp: int = 0
        self.trig_state = SensorTrigState.UNKNOWN
        
    def set_sample(self, value, timestamp, trig_state):
        self.value = value
        self.timestamp = timestamp
        self.trig_state = trig_state
    
    def get_sample(self):
        return self.value, self.timestamp, self.trig_state


class IrSensor:
    def __init__(self, mcp_channel :int, sensor_trig_threshold: int):
        self.mcp_channel = mcp_channel
        self.sensor_trig_threshold = sensor_trig_threshold
        
    def get_sensor_data(self):
        # read sensor value and timestamp
        sensor_read = AnalogIn(mcp, self.mcp_channel)
        value = sensor_read.value
        timestamp = round(time.time()*1000)
        
        # evaluate readout value to determine if sensor was trigged (blocked)
        trig_state = SensorTrigState.NO_TRIG
        if(value < self.sensor_trig_threshold):   # detect sensor trig. below threshold == trig, above threshold = no trig
            trig_state = SensorTrigState.TRIG    # trig detected
        else:
            trig_state = SensorTrigState.NO_TRIG  # no trig detected
        return value, timestamp, trig_state
    

class SensorHandler:
    def __init__(self, number_of_sensors: int, num_sample_columns: int, num_consecutive_trigs):
        self.number_of_sensors = number_of_sensors
        self.num_sample_columns = num_sample_columns
        self.num_consecutive_trigs = num_consecutive_trigs
        self.index_counter = 0
        self.sensor_log_sample_array = self.create_log_sample_array(self.number_of_sensors, self.num_sample_columns)
        self.consecutive_trigs_array = self.create_log_sample_array(self.number_of_sensors, self.num_consecutive_trigs)

    def reset(self):
        """Clear all logged samples and counters."""
        logging.info("All logged samples and counters cleared")
        self.index_counter = 0
        self.sensor_log_sample_array = self.create_log_sample_array(self.number_of_sensors, self.num_sample_columns)
        self.consecutive_trigs_array = self.create_log_sample_array(self.number_of_sensors, self.num_consecutive_trigs)

    def register_log_sample(self, sensor_id, value: int, timestamp: int, trig_state: SensorTrigState):
        # check if there are any empty columns to store sample in, otherwise create more columns
        # check for emty columns only when all sensors have stored their data samples (1st sensor_id is 'sensor0'
        if(sensor_id == self.number_of_sensors - 1):
            #print(np.shape(self.sensor_log_sample_array)[1])
            if(np.shape(self.sensor_log_sample_array)[1] <= self.index_counter + 1):    # check if all array columns are occupied
                new_columns = self.create_log_sample_array(self.number_of_sensors, 200)     # create 200 extra columns
                self.sensor_log_sample_array = np.append(self.sensor_log_sample_array, new_columns, 1)
        
        # store log sample
        self.sensor_log_sample_array[sensor_id][self.index_counter].set_sample(value, timestamp, trig_state)

        # increase index_counter when all sensors have stored their data samples, first sensor_id is 'sensor0'
        if(sensor_id == self.number_of_sensors - 1):
            self.index_counter += 1
        return self.index_counter

    def create_log_sample_array(self, number_of_sensors: int, num_of_columns):
        return np.array([[SensorSample() for _ in range(num_of_columns)] for _ in range(number_of_sensors)], dtype=object)    # create an number_of_sensors dimensional array
                                
    def get_log_sample(self, sensor_id, sample_index):
        return self.sensor_log_sample_array[sensor_id][sample_index]
    
    def get_sensor_log_sample_array(self):
        return self.sensor_log_sample_array
    
    def get_element_consecutive_trigs_array(self, sensor_id, sample_index):
        return self.consecutive_trigs_array[sensor_id][sample_index]
    
    def get_consecutive_trigs_array(self):
        return self.consecutive_trigs_array


class CountdownTimer:
    def __init__(self, delay):
        self.delay = delay
        self.fire_time = time.monotonic() + delay
        self.started = False
    
    def start(self):
        # start or restart the timer
        self.fire_time = time.monotonic() + self.delay
        self.started = True

    def cancel(self):
        self.fire_time = None
        self.started = False

    def is_started(self):
        return self.started
    
    def ready(self):
        if not self.started or self.fire_time is None:
            return False
        
        if time.monotonic() >= self.fire_time:
            self.started = False
            return True
        
        return False


class SensorsState(Enum):
    NO_TRIG = 0
    EXACTLY_ONE_TRIG = 1
    ALL_TRIG = 2
    UNKNOWN = 3


class AppLoggingState(Enum):
    INIT = 0
    IDLE = 1
    LOG_START = 2
    LOGGING = 3
    LOG_STOP = 4
    LOG_EVALUATION = 5


class SetLogIndex(Enum):
    STOP = 0
    START = 1


class MovingDirection(Enum):
    ENTRY = "ENTRY"
    EXIT = "EXIT"
    INVALID = "INVALID"


class SensorStatusPublisher(threading.Thread):
    """
    Writes each IR sensor's current state to the table sensor_status (one row per sensor):
    state = TRIG (blocked) or NO_TRIG (free), the latest analog value and updated_ms (ms since epoch).
    Written when a state changes and otherwise every heartbeat seconds, so the web page can tell that the app is alive.
    Runs in its own thread with its own database connection: a slow or missing database never delays the sensor readout.
    Only verified (stable) states are published; an UNKNOWN state keeps the last stable state.
    """
    CREATE_SQL = (
        "CREATE TABLE IF NOT EXISTS sensor_status ("
        " sensor_id TINYINT UNSIGNED NOT NULL PRIMARY KEY,"
        " state VARCHAR(10) NOT NULL,"
        " value INT NOT NULL,"
        " updated_ms BIGINT NOT NULL)"
    )
    UPSERT_SQL = (
        "INSERT INTO sensor_status (sensor_id, state, value, updated_ms) VALUES (?, ?, ?, ?) "
        "ON DUPLICATE KEY UPDATE state = VALUES(state), value = VALUES(value), updated_ms = VALUES(updated_ms)"
    )

    def __init__(self, app, interval=0.25, heartbeat=5.0, retry_delay=30.0):
        super().__init__(name="sensor-status", daemon=True)
        self.app = app
        self.interval = interval          # how often (s) the state is checked
        self.heartbeat = heartbeat        # rewrite at least this often (s) even if nothing changed
        self.retry_delay = retry_delay    # wait this long (s) before reconnecting after a database error
        self.conn = None
        self.known_states = [None] * app.number_of_sensors
        self.last_written = None
        self.last_write_time = 0.0
        self.retry_at = 0.0

    def run(self):
        logging.info("Sensor status publisher started")
        while True:
            time.sleep(self.interval)
            try:
                self._tick()
            except Exception as e:      # never let the thread die: log, drop the connection and retry later
                logging.warning("Sensor status: database write failed (%s), retrying in %d s", e, self.retry_delay)
                self._close()
                self.retry_at = time.monotonic() + self.retry_delay

    def _tick(self):
        states = list(self.app.verified_sensor_trig_state)
        values = list(self.app.latest_sensor_values)
        for sensor_id, state in enumerate(states[:len(self.known_states)]):
            if state in (SensorTrigState.TRIG, SensorTrigState.NO_TRIG):
                self.known_states[sensor_id] = state
        if any(state is None for state in self.known_states):
            return                      # no stable state yet for every sensor

        snapshot = [state.name for state in self.known_states]
        now = time.monotonic()
        if snapshot == self.last_written and now - self.last_write_time < self.heartbeat:
            return
        if self.conn is None:
            if now < self.retry_at:
                return
            self._connect()

        timestamp = round(time.time() * 1000)
        cur = self.conn.cursor()
        cur.executemany(self.UPSERT_SQL,
                        [(sensor_id, snapshot[sensor_id], int(values[sensor_id]), timestamp)
                         for sensor_id in range(len(snapshot))])
        self.conn.commit()
        cur.close()
        if snapshot != self.last_written:
            logging.info("Sensor status: %s", ", ".join(f"sensor{i} {s}" for i, s in enumerate(snapshot)))
        self.last_written = snapshot
        self.last_write_time = now

    def _connect(self):
        self.conn = mariadb.connect(
            user=db_user,
            password=db_password,
            host="localhost",
            port=3306,
            database=db_name,
            connect_timeout=2
        )
        try:
            cur = self.conn.cursor()
            cur.execute(self.CREATE_SQL)    # creates the table the first time (needs CREATE privilege; otherwise create it by hand)
            self.conn.commit()
            cur.close()
        except mariadb.Error as e:
            logging.warning("Sensor status: could not create table sensor_status (%s)", e)
        logging.info("Sensor status: connected to database")

    def _close(self):
        if self.conn is not None:
            try:
                self.conn.close()
            except Exception:
                pass
        self.conn = None


class ObservationWriter(threading.Thread):
    """
    Writes observations to the table observations in its own thread, so a slow or missing database never delays the
    sensor readout. add() saves the observation to pending_file before it returns, and it is removed from there only
    when the database has confirmed it. Failed writes are retried every retry_delay seconds and at the next start.
    """
    # a retry after a lost confirmation must not store the same observation twice
    INSERT_SQL = (
        "INSERT INTO observations (timestamp, moving_direction) "
        "SELECT ?, ? FROM DUAL WHERE NOT EXISTS (SELECT 1 FROM observations WHERE timestamp = ?)"
    )

    # the latest passage before an observation; INVALID is not a passage
    PREVIOUS_SQL = (
        "SELECT timestamp, moving_direction FROM observations "
        "WHERE timestamp < ? AND moving_direction IN ('ENTRY', 'EXIT') ORDER BY timestamp DESC LIMIT 1"
    )

    def __init__(self, pending_file, retry_delay=30.0):
        super().__init__(name="observation-writer", daemon=True)
        self.pending_file = pending_file
        self.retry_delay = retry_delay    # wait this long (s) before the next try after a database error
        self.lock = threading.Lock()      # protects pending and pending_file
        self.new_observation = threading.Event()
        self.pending = self._load()       # list of [timestamp, direction], oldest first

    def add(self, timestamp, direction):
        with self.lock:
            self.pending.append([int(timestamp), direction])
            self._save()
        self.new_observation.set()

    def run(self):
        if self.pending:
            logging.info("DB: %d unsaved observation(s) from the last run", len(self.pending))
        while True:
            self.new_observation.clear()
            try:
                self._flush()
            except Exception as e:      # never let the thread die: the observations are still pending, retry later
                logging.error("DB: %d observation(s) not written (%s), retrying in %d s", len(self.pending), e, self.retry_delay)
            self.new_observation.wait(self.retry_delay if self.pending else None)

    def _flush(self):
        with self.lock:
            rows = list(self.pending)
        if not rows:
            return
        conn = mariadb.connect(
            user=db_user,
            password=db_password,
            host="localhost",
            port=3306,
            database=db_name,
            connect_timeout=2
        )
        try:
            cur = conn.cursor()
            repeated = []       # (direction, time of the previous passage, time of this passage)
            for timestamp, direction in rows:
                cur.execute(self.INSERT_SQL, (timestamp, direction, timestamp))
                if direction in ("ENTRY", "EXIT"):
                    cur.execute(self.PREVIOUS_SQL, (timestamp,))
                    previous = cur.fetchone()
                    if previous is not None and previous[1] == direction:
                        repeated.append((direction, previous[0], timestamp))
            conn.commit()
        finally:
            conn.close()
        with self.lock:
            del self.pending[:len(rows)]    # observations added during the write are kept
            self._save()
        logging.info("DB: saved %s", ", ".join(f"{direction} {timestamp}" for timestamp, direction in rows))
        if repeated:
            self._start_debug_event(repeated)

    def _start_debug_event(self, repeated):
        """Two ENTRY or two EXIT in a row: a passage was probably missed or misjudged, save the debug lines."""
        def clock(ms):
            return time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(ms / 1000))
        title = ", ".join(f"two {direction} in a row: {clock(first)} and {clock(second)}" for direction, first, second in repeated)
        logging.info("%s, debug.log is written when the sensors have been free for %d s", title, debug_buffer.seconds_after)
        debug_buffer.start_event(title)

    def _load(self):
        try:
            with open(self.pending_file, encoding="utf-8") as f:
                return [[int(timestamp), str(direction)] for timestamp, direction in json.load(f)]
        except FileNotFoundError:
            return []
        except (OSError, ValueError, TypeError) as e:
            logging.error("DB: could not read %s (%s), it is kept as .corrupt", self.pending_file, e)
            try:
                os.replace(self.pending_file, self.pending_file + ".corrupt")
            except OSError:
                pass
            return []

    def _save(self):
        # written to a temporary file first, so a power failure cannot leave a half-written file
        try:
            tmp = self.pending_file + ".tmp"
            with open(tmp, "w", encoding="utf-8") as f:
                json.dump(self.pending, f)
                f.flush()
                os.fsync(f.fileno())
            os.replace(tmp, self.pending_file)
        except OSError as e:
            logging.error("DB: could not write %s (%s), the observations are only kept in memory", self.pending_file, e)


class TrigEvaluationManager:
    def __init__(self):
        self.sensor_trig_threshold = 1000   # sensor digital value (0 - 65535) to represent IR-sensor detection, a value below threshold means sensor is trigged/blocked
        self.number_of_sensors = 2
        self.sensors = []   # list containing all sensors
        self.initial_num_sample_columns = 1000  # specifies number of columns for the initial log array
        self.readout_frequency = 50  # Hz
        self.debounce_time = 0.08    # s: a sensor must keep the same state this long to be verified (stable)
        self.max_index_counter = 15 * 60 * self.readout_frequency  # maximum number of colums (length) om sample array (15 min)
        self.current_index_counter = 0  # current index of sensor_log_sample_array
        self.next_index_counter = 0     # next index of sensor_log_sample_array 
        self.num_consecutive_trigs = max(2, round(self.debounce_time * self.readout_frequency))     # columns, number of sensor trigs in a consecutive order to count it as a trig (4 at 50 Hz)
        self.sensor_handler = SensorHandler(self.number_of_sensors, self.initial_num_sample_columns, self.num_consecutive_trigs)
        self.verified_sensor_trig_state = [SensorTrigState.UNKNOWN, SensorTrigState.UNKNOWN]
        self.prev_verified_sensor_trig_state = [SensorTrigState.UNKNOWN, SensorTrigState.UNKNOWN]
        self.current_state = AppLoggingState.INIT  # keeps track of current app logging state
        self.previous_state = AppLoggingState.INIT  # keeps track of the previous app logging state
        self.log_start_index = 0     # index at sensor_log_sample_array when logging is started
        self.log_stop_index = 0      # index at sensor_log_sample_array when logging is stopped
        self.log_stop_index_part1 = 0
        self.log_start_index_part2 = 0
        self.log_started_timeout = 5    
        self.log_finished_timeout = 5   # timeout in seconds (before stopping logging and evaluate trig result) after logging has started and sensor state is NO_TRIG
        self.countdown_timers = {
            SensorsState.EXACTLY_ONE_TRIG: CountdownTimer(self.log_started_timeout),  # timeout if only one sensor triggers
            SensorsState.NO_TRIG: CountdownTimer(self.log_finished_timeout), # timeout before evaluate logs after sensors all sensors are unblocked (NO_TRIG)
        }
        self.sensor_trig_arrays_part1 = []
        self.sensor_trig_arrays_part2 = []
        self.sensor_mean_values_part1 = []
        self.sensor_mean_values_part2 = []
        self.first_trig_sensor_id = None    # stores and in value referring to sensor_id of the sensor that trigged first
        self.latest_trig_timestamp = 0      # the latest/highest timestamp of any of the sensors that trigged
        self.identified_moving_direction = []
        self.all_sensors_trigged_simultaniously = False     # keeps track of if both sensors were trigged at the same any time during logging. Used for validating the _detect_moving_direction() 
        self.latest_sensor_values = [0] * self.number_of_sensors  # latest analog value per sensor (read by SensorStatusPublisher)
        self.status_publisher = SensorStatusPublisher(self)
        self.observation_writer = ObservationWriter(PENDING_FILE)   # writes observations, keeps them if the database is down

    def run(self):
        logging.info("cat_observer main.py %s started", VERSION)
        for sensor_id in range(self.number_of_sensors):
            self.sensors.append(IrSensor(sensor_id, self.sensor_trig_threshold))
        self.status_publisher.start()   # publishes the sensors' free/blocked state to the database for the web page
        self.observation_writer.start()
    
        period = 1 / self.readout_frequency
        next_readout = time.monotonic()
        while(True):    
            for sensor_id, sensor in enumerate(self.sensors):
                sensor_data = sensor.get_sensor_data()
                self.latest_sensor_values[sensor_id] = sensor_data[0]
                self.next_index_counter = self.sensor_handler.register_log_sample(sensor_id, *sensor_data)    # '*' unpacks the tuple returned from the function call
            
                self.current_index_counter = self.next_index_counter - 1

            # per-sample debug lines only when something happens, otherwise they would fill the debug buffer in a few minutes
            samples = [self.sensor_handler.get_log_sample(sensor_id, self.current_index_counter) for sensor_id in range(self.number_of_sensors)]
            blocked = any(sample.trig_state == SensorTrigState.TRIG for sample in samples)
            if blocked:
                debug_buffer.sensor_blocked()
            log_samples = self.current_state != AppLoggingState.IDLE or blocked
            if log_samples:
                for sensor_id, sample in enumerate(samples):
                    logging.debug("sensor_id, list_index: (%d, %d)", sensor_id, self.current_index_counter)
                    logging.debug("%s | %d | %d", sample.trig_state.name, sample.timestamp, sample.value)

            # wait for the next readout; the time spent on the work above and below is included in the period
            next_readout += period
            delay = next_readout - time.monotonic()
            if delay > 0:
                time.sleep(delay)
            else:
                next_readout = time.monotonic()     # running late: start over from now instead of catching up in a burst

            # start adding samples to the consecutive_trigs array and analyse it when number of samples exceeds size of the consecutive_trigs array
            if(self.current_index_counter >= self.num_consecutive_trigs - 1):
                self.verify_sensor_trig_states()
            
            self.update_logging_state()
            if log_samples:
                logging.debug("verified_sensor_trig_state: %s, current_state: %s", [state.name for state in self.verified_sensor_trig_state], self.current_state.name)

    def verify_sensor_trig_states(self):
        # add samples to consecutive_trigs_array
        for sensor_id in range(self.number_of_sensors):
            for list_index in range(self.num_consecutive_trigs):
                self.sensor_handler.consecutive_trigs_array[sensor_id][list_index] = self.sensor_handler.get_log_sample(sensor_id, self.current_index_counter - ((self.num_consecutive_trigs - 1) - list_index))
  
        # check if trig state is stable by verifying that all elements in a row only have the same trig state. Independtly of what trig state the other row have
        trig_states = np.array([[sample.trig_state.name for sample in row] for row in self.sensor_handler.consecutive_trigs_array])
        row_check = np.all(trig_states == trig_states[:, [0]], axis=1)
        #print(row_check)

        # store current verified trig state for the sensors
        self.verified_sensor_trig_state = []    # clear array at each iteration to only store current trig state for the sensors
        for sensor_id, is_stable in enumerate(row_check):
            if is_stable == True:
                self.verified_sensor_trig_state.append(self.sensor_handler.consecutive_trigs_array[sensor_id][0].trig_state)
            elif is_stable == False:
                self.verified_sensor_trig_state.append(SensorTrigState.UNKNOWN) 
        new_state = self.verified_sensor_trig_state

        if new_state != self.prev_verified_sensor_trig_state:
            logging.info("verified_sensor_trig_state Transition: %s → %s", [sensor_id.name for sensor_id in self.prev_verified_sensor_trig_state] , [sensor_id.name for sensor_id in new_state])
            self.prev_verified_sensor_trig_state = new_state.copy()

    def update_sensors_state(self):
        sensors_state = SensorsState.UNKNOWN
        if all(s == SensorTrigState.NO_TRIG for s in self.verified_sensor_trig_state):
            sensors_state = SensorsState.NO_TRIG
        elif sum(s == SensorTrigState.TRIG for s in self.verified_sensor_trig_state) == 1:
            sensors_state = SensorsState.EXACTLY_ONE_TRIG
        elif all(s == SensorTrigState.TRIG for s in self.verified_sensor_trig_state):
            sensors_state = SensorsState.ALL_TRIG
        return sensors_state
    
    def update_logging_state(self):
        sensors_state = self.update_sensors_state()

        if self.current_state == AppLoggingState.INIT:
            if self.current_index_counter < self.num_consecutive_trigs - 1:
                return
            
            if sensors_state == SensorsState.NO_TRIG:
                #self.current_state = AppLoggingState.IDLE
                self.enter_state(AppLoggingState.IDLE)
        
        elif self.current_state == AppLoggingState.IDLE:
            if sensors_state == SensorsState.EXACTLY_ONE_TRIG:
                # Detect which sensor triggered first
                self.first_trig_sensor_id = self.verified_sensor_trig_state.index(SensorTrigState.TRIG)
                self.enter_state(AppLoggingState.LOG_START)

            elif sensors_state == SensorsState.ALL_TRIG:
                self.first_trig_sensor_id = None    # both sensors trigged at the same time → INVALID
                self.enter_state(AppLoggingState.LOG_START)

            elif sensors_state == SensorsState.NO_TRIG:
                if self.current_index_counter > self.max_index_counter:   # prevent sample_log_array from growing to infinate size
                    self.clear_log_memory()
        
        elif self.current_state == AppLoggingState.LOG_START:
            self.enter_state(AppLoggingState.LOGGING)

        
        # elif self.current_state == AppLoggingState.LOG_START:
        #     if sensors_state == SensorsState.ALL_TRIG:
        #         #self.current_state = AppLoggingState.LOGGING
        #         self.enter_state(AppLoggingState.LOGGING)

        #     elif sensors_state == SensorsState.EXACTLY_ONE_TRIG:
        #         if self.countdown_timers[SensorsState.EXACTLY_ONE_TRIG].is_started() == False:
        #             self.countdown_timers[SensorsState.EXACTLY_ONE_TRIG].start()    # start timer to timeout if only one sensor is trigged

        #         if self.countdown_timers[SensorsState.EXACTLY_ONE_TRIG].ready():    # if timer finishes, set log stop index
        #             self.enter_state(AppLoggingState.LOG_STOP)
            
        #     else:
        #         self.countdown_timers[SensorsState.EXACTLY_ONE_TRIG].cancel()    # start timer to timeout if only one sensor is trigged
        
        
        elif self.current_state == AppLoggingState.LOGGING:
            if sensors_state == SensorsState.NO_TRIG:
                if self.countdown_timers[SensorsState.NO_TRIG].is_started() == False:
                    self.countdown_timers[SensorsState.NO_TRIG].start()

                if self.countdown_timers[SensorsState.NO_TRIG].ready():
                    self.enter_state(AppLoggingState.LOG_STOP)
            
            elif sensors_state == SensorsState.EXACTLY_ONE_TRIG:
                self.countdown_timers[SensorsState.NO_TRIG].cancel()
            
            elif sensors_state == SensorsState.ALL_TRIG:
                self.all_sensors_trigged_simultaniously = True  # both sensors were trigged at same time any time during the logging
                self.countdown_timers[SensorsState.NO_TRIG].cancel()
        
        elif self.current_state == AppLoggingState.LOG_STOP:
            logging.info("first_trig_sensor_id: %s", self.first_trig_sensor_id)
            self.enter_state(AppLoggingState.LOG_EVALUATION)

        elif self.current_state == AppLoggingState.LOG_EVALUATION:
            self.enter_state(AppLoggingState.INIT)

    def enter_state(self, new_state):
        if new_state == self.current_state:     # no state change since current state is same as new state
           return
        
        logging.info("AppLoggingState Transition: %s → %s",
            self.current_state.name,
            new_state.name)
        
        self.previous_state = self.current_state
        self.current_state = new_state

        if new_state == AppLoggingState.INIT:
            self.clear_log_memory()     # clear memory logs
        elif new_state == AppLoggingState.IDLE:
            pass
        elif new_state == AppLoggingState.LOG_START:
            self.capture_start_stop_index(SetLogIndex.START)    # set log start index
            
            #if self.countdown_timers[SensorsState.EXACTLY_ONE_TRIG].ready():    # if timer finishes, set log stop index
            #    self.capture_start_stop_index(SetLogIndex.STOP)

        elif new_state == AppLoggingState.LOGGING:
            pass
            #self.countdown_timers[SensorsState.EXACTLY_ONE_TRIG].cancel()   # cancel timer if all sensor have been trigged
            
        elif new_state == AppLoggingState.LOG_STOP:
            self.capture_start_stop_index(SetLogIndex.STOP)     # set log stop index

        elif new_state == AppLoggingState.LOG_EVALUATION:
            try:
                self.evaluate_logs()
            except Exception:       # log the error and go on with the next passage
                logging.exception("Evaluation of the logged passage failed")
            
    def capture_start_stop_index(self, action):
        # capture sample index when app logging is set to start and stop respectively
        if action == SetLogIndex.START:
            self.log_start_index = self.next_index_counter - self.num_consecutive_trigs   # adjust index to the first sample when sensor was firstly trigged
            logging.info("log_start_index: %d", self.log_start_index)
        elif action == SetLogIndex.STOP:
            self.log_stop_index = self.next_index_counter
            logging.info("log_stop_index: %d", self.log_stop_index)
    
    def _get_last_double_trig_index(self):
        sample_index = self.log_stop_index
        # start from log_stop_index, loop through index backwards from highest index to capture last index where both sensors were trigged at the same time
        for sample_index in range(self.log_stop_index, self.log_start_index, -1): 
            if all(self.sensor_handler.get_log_sample(sensor_id, sample_index).trig_state == SensorTrigState.TRIG
                for sensor_id in range(self.number_of_sensors)):
        
                # store index for the mean value computation
                self.log_start_index_part2 = sample_index
                self.log_stop_index_part1 = sample_index - 1
                return True     # a "double trig" at a specific index was found, break the loop and exit the function
        
        return False    # no index with "double trig" was found

    def evaluate_logs(self):
        # capture last index where both sensors were trigged at the same time
        double_trig = self._get_last_double_trig_index()
        if double_trig == True:
            logging.debug("a double trig found at index: %d", self.log_start_index_part2)
        else:
            logging.debug("no double trig found")
        
        # extract sensor trigs and store in a list containing the trigs as sublists for each sensor
        self.sensor_trig_arrays_part1 = self._extract_sensor_trigs(self.log_start_index, self.log_stop_index_part1)
        self.sensor_trig_arrays_part2 = self._extract_sensor_trigs(self.log_start_index_part2, self.log_stop_index)
        
        self.sensor_mean_values_part1 = self._compute_sensor_means(self.sensor_trig_arrays_part1)
        self.sensor_mean_values_part2 = self._compute_sensor_means(self.sensor_trig_arrays_part2)

        # print all conditions required for valid moving direction
        logging.info("all sensors trigged simultaniously minimum once: %s", self.all_sensors_trigged_simultaniously)
        logging.info("first trig sensor id: %s", self.first_trig_sensor_id)

        logging.info("sensor_mean_values_part1:")
        for sensor_id, mean in enumerate(self.sensor_mean_values_part1):
            logging.info("sensor%d mean timestamp: %.3f", sensor_id, mean)

        logging.debug("sensor_trig_arrays_part1:")
        for sensor_id, sensor_samples in enumerate(self.sensor_trig_arrays_part1):
            logging.debug("sensor%d trig timestamps:", sensor_id)
            for sample in sensor_samples:
                logging.debug("%s | %d", sample.trig_state.name, sample.timestamp)
        
        logging.info("sensor_mean_values_part2:")
        for sensor_id, mean in enumerate(self.sensor_mean_values_part2):
            logging.info("sensor%d mean timestamp: %.3f", sensor_id, mean)

        logging.debug("sensor_trig_arrays_part2:")
        for sensor_id, sensor_samples in enumerate(self.sensor_trig_arrays_part2):
            logging.debug("sensor%d trig timestamps:", sensor_id)
            for sample in sensor_samples:
                logging.debug("%s | %d", sample.trig_state.name, sample.timestamp)

        self._detect_moving_direction()
        self._write_to_database()

    def _compute_sensor_means(self, sensor_trig_arrays):
        sensor_mean_values = []
        for sensor_id, sensor_samples in enumerate(sensor_trig_arrays):
            total = 0
            counter = 0
            mean_value = 0
            for sample in sensor_samples:
                total += sample.timestamp 
                counter += 1
                # extract the latest trig timestamp
                if sample.timestamp > self.latest_trig_timestamp:
                    self.latest_trig_timestamp = sample.timestamp
            # calculate timestamp mean value for each sensor
            if counter > 0:
                mean_value = total / counter
            else:
                None
            # store sensor trig mean value for each sensor, sensor_id is represented by the index position in the list
            sensor_mean_values.append(mean_value)

        return sensor_mean_values

    def _extract_sensor_trigs(self, start_index, stop_index):
        sensor_trig_arrays = []
        for sensor_id, sensor in enumerate(self.sensors):
            sensor_trigs = []
            for index in range(start_index, stop_index):
                sample = self.sensor_handler.get_log_sample(sensor_id, index)
                if sample.trig_state == SensorTrigState.TRIG:
                    sensor_trigs.append(sample)

            sensor_trig_arrays.append(sensor_trigs)    # store the trig list for each sensor at list index in sensor_trig_arrayssensor_id that represent the sensor id (sensor0 array at index 0 etc.)
        return sensor_trig_arrays

    
    def _detect_moving_direction(self):
        """
        Determines ENTRY / EXIT / INVALID based on sensor mean timestamps and if both sensors were trigged during logging state
        Assumes exactly 2 sensors.
        """
        self.identified_moving_direction.append(self.latest_trig_timestamp)   # add latest verified_sensor_trig timestamp
        # sanity checks
        if len(self.sensor_mean_values_part1) != 2 or len(self.sensor_mean_values_part2) != 2:
            self.identified_moving_direction.append(MovingDirection.INVALID)
            logging.warning("%s: invalid sensor count", self.identified_moving_direction)
            return self.identified_moving_direction

        t0, t1 = self.sensor_mean_values_part1  # fetch mean value for each of the sensors in part1
        t2, t3 = self.sensor_mean_values_part2  # fetch mean value for each of the sensors in part2
        # If one or both sensors never trigged (mean value == 0)
        if t0 == 0 or t1 == 0 or t2 == 0 or t3 == 0:
            self.identified_moving_direction.append(MovingDirection.INVALID)
            logging.info("%s: one or both sensors never trigged", self.identified_moving_direction)
            return self.identified_moving_direction
        
        # Same timestamp → ambiguous
        if abs(t0 - t1) < 1e-6 or abs(t2 - t3) < 1e-6:
            self.identified_moving_direction.append(MovingDirection.INVALID)
            logging.info("%s: sensor mean values indicates sensors were trigged at same time", self.identified_moving_direction)
            return self.identified_moving_direction
        
        # verify that all sensors were trigged at the same time, anytime during logging (overlapping sensor trig)
        if self.all_sensors_trigged_simultaniously == False:
            self.identified_moving_direction.append(MovingDirection.INVALID)
            logging.info("%s: sensors were never trigged at same time, anytime during logging", self.identified_moving_direction)
            return self.identified_moving_direction

        # direction determination
        if t0 < t1 and t2 < t3:
            expected_first = 0
            direction = MovingDirection.EXIT
        else:
            expected_first = 1
            direction = MovingDirection.ENTRY
        
        # check which sensor that trigged first during logging state
        if self.first_trig_sensor_id != expected_first:
            self.identified_moving_direction.append(MovingDirection.INVALID)
            logging.info("%s: direction mismatch, order of sensors mean values does not match the first trigged sensor", self.identified_moving_direction)
        else:
            self.identified_moving_direction.append(direction)
            logging.info("%s: detected moving direction", self.identified_moving_direction)
        
        return self.identified_moving_direction
    
    def _write_to_database(self):
        timestamp, direction = self.identified_moving_direction
        self.observation_writer.add(timestamp, direction.name)

    def clear_log_memory(self):
        # reset sensor handler buffers
        self.sensor_handler.reset()
        
        # reset variables
        self.first_trig_sensor_id = None
        self.latest_trig_timestamp = 0
        self.all_sensors_trigged_simultaniously = False

        # reset counters
        self.current_index_counter = 0
        self.next_index_counter = 0

        # reset indices
        self.log_start_index = 0
        self.log_stop_index = 0
        self.log_stop_index_part1 = 0
        self.log_start_index_part2 = 0

        # clear evaluation results
        self.sensor_trig_arrays_part1 = []
        self.sensor_trig_arrays_part2 = []
        self.sensor_mean_values_part1 = []
        self.sensor_mean_values_part2 = []
        self.identified_moving_direction = []

        # reset verified trig states
        self.verified_sensor_trig_state = [SensorTrigState.UNKNOWN for _ in range(self.number_of_sensors)]
        self.prev_verified_sensor_trig_state = [SensorTrigState.UNKNOWN for _ in range(self.number_of_sensors)]

        # cancel timers
        for timer in self.countdown_timers.values():
            timer.cancel()


def main():
    app = TrigEvaluationManager()
    app.run()

if __name__ == "__main__":
   main()
