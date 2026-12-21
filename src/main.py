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
import sys
import threading
import json
import queue
import signal
import collections
import math
from secrets import db_user, db_password, db_name

# Version (vMAJOR.MINOR): MAJOR for new or changed functions, MINOR for small adjustments.
# v1.0  2026-12-21  the version as it was before version numbering
# v1.1  2026-12-21  the IR sensors' current state (free/blocked) is written to the table sensor_status
#                   (own thread, every change + every 5 s) so that the web page can show it live
# v1.2  2026-12-21  "movement" renamed to "moving" (MovingDirection, identified_moving_direction,
#                   _detect_moving_direction); the database column is now observations.moving_direction
# v1.3  2026-12-21  observations are never lost: they are written by ObservationWriter (own thread) with a queue
#                   that is kept on disk and retried if the database is down, and an error in the evaluation is
#                   logged instead of being swallowed. LOGGING ends after max_logging_time (INVALID is stored), so
#                   something left in the flap can no longer lock the detection. Per-sample debug logging only
#                   with CAT_OBSERVER_DEBUG=1 (spares the SD card). Clean shutdown on SIGTERM.
# v1.4  2026-12-21  the direction is decided from the order the beams are blocked and freed in the raw samples
#                   (sequence based) instead of mean timestamps: the side the cat came from is the state just
#                   before the first moment both beams are blocked, the side it left on is the state just after
#                   the last. In and out on the same side (PEEK) is logged but no longer stored as a passage.
#                   The first sensor to trigger is taken from the raw samples, not from the verified state, so a
#                   fast cat that blocks both beams within one verification window is no longer INVALID.
# v1.5  2026-12-21  rotated debug logs are named debug_1.log, debug_2.log, ... instead of debug.log.1, ...
# v1.6  2026-12-21  debug buffer: all debug lines from the last 2 minutes are kept in memory instead of being
#                   written to the SD card. The buffer is written to debug.log when two EXIT or two ENTRY come in
#                   a row, or on a PEEK, and again 2 minutes after the event when both sensors are free (the
#                   lines after it). CAT_OBSERVER_DEBUG=1 still writes everything to debug.log live, as before.
# v1.7  2026-12-21  a logged window is split where both beams have been free for at least 0.5 s, and each part is
#                   evaluated on its own. Two passages within the 5 s wait (e.g. out and straight back in) are
#                   now stored as two observations instead of cancelling each other out as a PEEK. A short blip
#                   next to a real passage (the flap swinging, a sniff at a sensor) is ignored, not stored.
VERSION = "v1.7"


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
LIVE_DEBUG = os.environ.get("CAT_OBSERVER_DEBUG") == "1"   # everything to debug.log live (~22 kB/s, ~30 min history)
DEBUG = True                    # debug lines are always created: kept in the memory buffer (or written live with LIVE_DEBUG)
DEBUG_BUFFER_SECONDS = 120      # the buffer holds the debug lines from this many seconds back
DEBUG_FOLLOWUP_SECONDS = 120    # the lines after an event are written this long after it, once both sensors are free
PENDING_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "pending_observations.json")  # unsaved observations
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
file_handler_debug.setLevel(logging.DEBUG)   # gets the buffer when an event is written (or everything with LIVE_DEBUG)
def numbered_name(name):
    """Backup files from the rotation are named debug_1.log, debug_2.log, ... instead of debug.log.1, debug.log.2, ..."""
    base, _, number = name.rpartition(".")
    if number.isdigit():
        root, ext = os.path.splitext(base)
        return f"{root}_{number}{ext}"
    return name


file_handler_debug.namer = numbered_name

file_handler_info = RotatingFileHandler(
    filename_info,
    mode='w',                  # overwrite after rotation
    maxBytes=5 * 1024 * 1024,  # 5 MB max
    backupCount=1,             # keep 1 old files
    encoding='utf-8'
)
file_handler_info.setLevel(logging.INFO)


class DebugBuffer(logging.Handler):
    """
    Keeps every log line (DEBUG and up) from the last `seconds` seconds in memory instead of on the SD card.
    dump() writes the lines that have not been written before to `target` (the debug.log handler), between two
    marker lines, so the same line never appears twice in debug.log. Lines are formatted only when written.
    2 minutes is ~31 000 lines (~20-30 MB of RAM on the Pi).
    """
    def __init__(self, seconds, target):
        super().__init__(level=logging.DEBUG)
        self.seconds = seconds
        self.target = target
        self.records = collections.deque()
        self.buf_lock = threading.Lock()
        self.dumped_until = 0.0         # created-time of the last line already written to debug.log

    def emit(self, record):
        with self.buf_lock:
            self.records.append(record)
            limit = record.created - self.seconds
            while self.records and self.records[0].created < limit:
                self.records.popleft()

    def dump(self, title):
        """Writes the buffered lines not written before. Returns the number of lines written."""
        with self.buf_lock:
            records = [r for r in self.records if r.created > self.dumped_until]
            if records:
                self.dumped_until = records[-1].created
        def marker(text):
            return logging.LogRecord("cat_observer", logging.INFO, __file__, 0, text, None, None, func="debug_buffer")
        span = (f"{time.strftime('%H:%M:%S', time.localtime(records[0].created))}-"
                f"{time.strftime('%H:%M:%S', time.localtime(records[-1].created))}") if records else "no new lines"
        self.target.acquire()
        try:
            self.target.emit(marker(f"===== DEBUG BUFFER START: {title} ({len(records)} lines, {span}) ====="))
            for r in records:
                self.target.emit(r)
            self.target.emit(marker(f"===== DEBUG BUFFER END: {title} ====="))
        finally:
            self.target.release()
        return len(records)


# logging config: info.log and the terminal get INFO; debug.log gets the debug buffer when an event happens
# (or everything live with CAT_OBSERVER_DEBUG=1)
debug_buffer = None if LIVE_DEBUG else DebugBuffer(DEBUG_BUFFER_SECONDS, file_handler_debug)
logging.basicConfig(
    level=logging.DEBUG,
    handlers=[console, file_handler_info] + ([file_handler_debug] if LIVE_DEBUG else [debug_buffer]),
    style="{",
    format="{asctime} - {funcName} - {levelname}: {message}",
    )
if not LIVE_DEBUG:     # debug.log is not among basicConfig's handlers then, so it gets the same format here
    file_handler_debug.setFormatter(logging.Formatter("{asctime} - {funcName} - {levelname}: {message}", style="{"))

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


def db_connect():
    return mariadb.connect(user=db_user, password=db_password, host="localhost", port=3306,
                           database=db_name, connect_timeout=2)


class ObservationWriter(threading.Thread):
    """
    Writes detected observations to the table observations in its own thread, so a slow database never delays
    the sensor readout. Observations that could not be written stay in a queue that is also kept on disk
    (PENDING_FILE) and are retried every retry_delay seconds and on the next start. Nothing is lost and the
    program never stops because the database is down. INSERT IGNORE: if timestamp is UNIQUE in the table,
    a retry can never create a duplicate.
    """
    INSERT_SQL = "INSERT IGNORE INTO observations (timestamp, moving_direction) VALUES (?, ?)"

    def __init__(self, pending_file, retry_delay=30.0):
        super().__init__(name="db-writer", daemon=True)
        self.pending_file = pending_file
        self.retry_delay = retry_delay
        self.queue = queue.Queue()
        self.lock = threading.Lock()
        self.pending = self._load()
        if self.pending:
            logging.info("DB: %d unsaved observation(s) from last run will be written", len(self.pending))

    def add(self, timestamp, direction):
        self.queue.put((int(timestamp), direction))

    def run(self):
        if self.pending:
            self._flush()                   # observations left from the last run: try right away
        while True:
            try:
                item = self.queue.get(timeout=self.retry_delay if self.pending else None)
            except queue.Empty:
                item = None
            if item:
                with self.lock:
                    self.pending.append(item)
                    self._save()
            if self.pending:
                self._flush()

    def _flush(self):
        with self.lock:
            rows = list(self.pending)
        try:
            conn = db_connect()
            try:
                cur = conn.cursor()
                cur.executemany(self.INSERT_SQL, rows)
                conn.commit()
                cur.close()
            finally:
                conn.close()
        except mariadb.Error as e:
            logging.error("DB: could not save %d observation(s) (%s), retrying in %d s",
                          len(rows), e, self.retry_delay)
            return
        with self.lock:
            self.pending = self.pending[len(rows):]
            self._save()
        logging.info("DB: saved %s", ", ".join(f"{d} {ts}" for ts, d in rows))

    def stop(self):
        """On shutdown: whatever is still in the queue is kept on disk for the next start."""
        with self.lock:
            while True:
                try:
                    self.pending.append(self.queue.get_nowait())
                except queue.Empty:
                    break
            self._save()
            if self.pending:
                logging.warning("DB: %d observation(s) not saved yet, kept in %s", len(self.pending), self.pending_file)

    def _load(self):
        try:
            with open(self.pending_file, encoding="utf-8") as f:
                return [tuple(x) for x in json.load(f)]
        except FileNotFoundError:
            return []
        except (OSError, ValueError) as e:
            logging.error("DB: could not read %s (%s)", self.pending_file, e)
            return []

    def _save(self):
        try:
            if not self.pending:
                if os.path.exists(self.pending_file):
                    os.remove(self.pending_file)
                return
            tmp = self.pending_file + ".tmp"
            with open(tmp, "w", encoding="utf-8") as f:
                json.dump(self.pending, f)
            os.replace(tmp, self.pending_file)
        except OSError as e:
            logging.error("DB: could not write %s (%s)", self.pending_file, e)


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


class TrigEvaluationManager:
    def __init__(self):
        self.sensor_trig_threshold = 1000   # sensor digital value (0 - 65535) to represent IR-sensor detection, a value below threshold means sensor is trigged/blocked
        self.number_of_sensors = 2
        self.sensors = []   # list containing all sensors
        self.initial_num_sample_columns = 1000  # specifies number of columns for the initial log array
        self.readout_frequency = 12  # Hz (12 Hz in run mode) 
        self.max_index_counter = 10000  # maximum number of colums (length) om sample array
        self.current_index_counter = 0  # current index of sensor_log_sample_array
        self.next_index_counter = 0     # next index of sensor_log_sample_array 
        self.num_consecutive_trigs = 4     # columns (5 columns in run mode) number of sensor trigs in a consecutive order to count it as a trig
        self.sensor_handler = SensorHandler(self.number_of_sensors, self.initial_num_sample_columns, self.num_consecutive_trigs)
        self.verified_sensor_trig_state = [SensorTrigState.UNKNOWN, SensorTrigState.UNKNOWN]
        self.prev_verified_sensor_trig_state = [SensorTrigState.UNKNOWN, SensorTrigState.UNKNOWN]
        self.current_state = AppLoggingState.INIT  # keeps track of current app logging state
        self.previous_state = AppLoggingState.INIT  # keeps track of the previous app logging state
        self.log_start_index = 0     # index at sensor_log_sample_array when logging is started
        self.log_stop_index = 0      # index at sensor_log_sample_array when logging is stopped
        self.log_started_timeout = 5    
        self.log_finished_timeout = 5   # timeout in seconds (before stopping logging and evaluate trig result) after logging has started and sensor state is NO_TRIG
        self.countdown_timers = {
            SensorsState.EXACTLY_ONE_TRIG: CountdownTimer(self.log_started_timeout),  # timeout if only one sensor triggers
            SensorsState.NO_TRIG: CountdownTimer(self.log_finished_timeout), # timeout before evaluate logs after sensors all sensors are unblocked (NO_TRIG)
        }
        self.first_trig_sensor_id = None    # sensor that was blocked first, taken from the raw samples at evaluation (None = both at once)
        self.latest_trig_timestamp = 0      # timestamp of the last raw sample where a sensor was blocked (stored as the observation time)
        self.sequence_path = ""             # the passage as a sequence of states, e.g. "10>11>01>00" (for the log)
        self.identified_moving_direction = []
        self.latest_sensor_values = [0] * self.number_of_sensors  # latest analog value per sensor (read by SensorStatusPublisher)
        self.status_publisher = SensorStatusPublisher(self)
        self.writer = ObservationWriter(PENDING_FILE)   # writes observations; keeps them if the database is down
        self.max_logging_time = 60      # s: LOGGING that has not ended after this is stopped and stored as INVALID
        self.logging_started = None     # time.monotonic() when LOG_START was entered
        self.last_valid_direction = None    # last stored ENTRY/EXIT (INVALID ignored), to spot two in a row
        self.debug_followup_at = None       # time.monotonic() when the lines after an event are written to debug.log
        self.debug_followup_title = ""

    def run(self):
        logging.info("cat_observer main.py %s started", VERSION)
        for sensor_id in range(self.number_of_sensors):
            self.sensors.append(IrSensor(sensor_id, self.sensor_trig_threshold))
        self.status_publisher.start()   # publishes the sensors' free/blocked state to the database for the web page
        self.writer.start()
        self.last_valid_direction = self._load_last_valid_direction()
        signal.signal(signal.SIGTERM, lambda *_: sys.exit(0))   # systemctl stop: unsaved observations are kept on disk
        try:
            self._loop()
        finally:
            logging.info("cat_observer main.py %s stopping", VERSION)
            self.writer.stop()

    def _loop(self):
        while(True):    
            for sensor_id, sensor in enumerate(self.sensors):
                sensor_data = sensor.get_sensor_data()
                self.latest_sensor_values[sensor_id] = sensor_data[0]
                self.next_index_counter = self.sensor_handler.register_log_sample(sensor_id, *sensor_data)    # '*' unpacks the tuple returned from the function call
            
                self.current_index_counter = self.next_index_counter - 1

            for sensor_id, sensor in enumerate(self.sensors):
                if not DEBUG:
                    break
                logging.debug("sensor_id, list_index: (%d, %d)", sensor_id, self.current_index_counter)
                logging.debug("%s | %d | %d", self.sensor_handler.get_log_sample(sensor_id, self.current_index_counter).trig_state.name, self.sensor_handler.get_log_sample(sensor_id, self.current_index_counter).timestamp, self.sensor_handler.get_log_sample(sensor_id, self.current_index_counter).value)
                    
            time.sleep(1/self.readout_frequency) # setting periodic time for the sensor read
            
            # start adding samples to the consecutive_trigs array and analyse it when number of samples exceeds size of the consecutive_trigs array
            if(self.current_index_counter >= self.num_consecutive_trigs - 1):
                self.verify_sensor_trig_states()
            
            self.update_logging_state()
            logging.debug("current_state: %s", self.current_state.name)
            self._check_debug_followup()

    def verify_sensor_trig_states(self):
        # add samples to consecutive_trigs_array
        for sensor_id in range(self.number_of_sensors):
            for list_index in range(self.num_consecutive_trigs):
                self.sensor_handler.consecutive_trigs_array[sensor_id][list_index] = self.sensor_handler.get_log_sample(sensor_id, self.current_index_counter - ((self.num_consecutive_trigs - 1) - list_index))
  
        for list_index in range(self.num_consecutive_trigs if DEBUG else 0):    # f-strings are built even when not logged
            for sensor_id in range(self.number_of_sensors):
                logging.debug(f"sensor_id, list_index: ({sensor_id}, {list_index})")
                logging.debug(f"{self.sensor_handler.get_element_consecutive_trigs_array(sensor_id, list_index).trig_state.name} | {self.sensor_handler.get_element_consecutive_trigs_array(sensor_id, list_index).timestamp} | {self.sensor_handler.get_element_consecutive_trigs_array(sensor_id, list_index).value}") 
                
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
        if DEBUG:
            logging.debug("verified_sensor_trig_state: %s", [sensor_id.name for sensor_id in self.verified_sensor_trig_state])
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
            if self.current_index_counter > self.max_index_counter:   # a sensor stays blocked: keep the buffer from growing
                self.clear_log_memory()
            if self.current_index_counter < self.num_consecutive_trigs - 1:
                return
            
            if sensors_state == SensorsState.NO_TRIG:
                #self.current_state = AppLoggingState.IDLE
                self.enter_state(AppLoggingState.IDLE)
        
        elif self.current_state == AppLoggingState.IDLE:
            if sensors_state == SensorsState.EXACTLY_ONE_TRIG:
                # Detect which sensor triggered first
                self.enter_state(AppLoggingState.LOG_START)

            elif sensors_state == SensorsState.ALL_TRIG:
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
            if time.monotonic() - self.logging_started > self.max_logging_time:
                self._abort_logging()       # something left in the flap: never stay in LOGGING for ever
                return

            if sensors_state == SensorsState.NO_TRIG:
                if self.countdown_timers[SensorsState.NO_TRIG].is_started() == False:
                    self.countdown_timers[SensorsState.NO_TRIG].start()

                if self.countdown_timers[SensorsState.NO_TRIG].ready():
                    self.enter_state(AppLoggingState.LOG_STOP)
            
            elif sensors_state == SensorsState.EXACTLY_ONE_TRIG:
                self.countdown_timers[SensorsState.NO_TRIG].cancel()
            
            elif sensors_state == SensorsState.ALL_TRIG:
                self.countdown_timers[SensorsState.NO_TRIG].cancel()
        
        elif self.current_state == AppLoggingState.LOG_STOP:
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
            self.logging_started = time.monotonic()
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
            except Exception:
                # logged with the full traceback instead of being swallowed; the program goes on with the next passage
                logging.exception("Evaluation of the logged passage failed")
            
    def _abort_logging(self):
        """LOGGING has gone on longer than max_logging_time without both sensors becoming free
        (something left in the flap, a cat lying in it, a dirty sensor): store INVALID and start over."""
        logging.warning("LOGGING stopped after %d s without both sensors becoming free, stored as INVALID",
                        self.max_logging_time)
        self.writer.add(round(time.time() * 1000), MovingDirection.INVALID.name)
        self.enter_state(AppLoggingState.INIT)    # INIT waits until both sensors are free before a new passage

    def capture_start_stop_index(self, action):
        # capture sample index when app logging is set to start and stop respectively
        if action == SetLogIndex.START:
            self.log_start_index = self.next_index_counter - self.num_consecutive_trigs   # adjust index to the first sample when sensor was firstly trigged
            logging.info("log_start_index: %d", self.log_start_index)
        elif action == SetLogIndex.STOP:
            self.log_stop_index = self.next_index_counter
            logging.info("log_stop_index: %d", self.log_stop_index)
    
    # ---------- Evaluation: sequence based (v1.4) ----------
    # The combined state of the two sensors in a raw sample: (sensor0 blocked, sensor1 blocked)
    #   (0,0) free   (1,0) only sensor 0   (1,1) both   (0,1) only sensor 1
    # A passage goes (1,0) > (1,1) > (0,1) for EXIT and (0,1) > (1,1) > (1,0) for ENTRY. What decides the direction
    # is the side the cat came from (the state just before the FIRST (1,1)) and the side it left on (the state
    # just after the LAST (1,1)). Stopping in the flap, pushing back and forth or a flap swinging back over a beam
    # afterwards does not change the result. Came and left on the same side = PEEK: not a passage.
    FREE, ONLY0, BOTH, ONLY1 = (0, 0), (1, 0), (1, 1), (0, 1)

    def _raw_window(self):
        """Raw samples of the logged passage. Starts a few samples before the verified start, so a short first
        trig (which the 4-sample verification missed) is included."""
        start = max(0, self.log_start_index - self.num_consecutive_trigs)
        return range(start, self.log_stop_index)

    def _raw_trig_rows(self, window):
        """Per sensor: a list of True/False (blocked) for each raw sample. Single-sample blips (one sample that
        differs from both neighbours) are evened out per sensor, so noise cannot create a false step."""
        rows = []
        for sensor_id in range(self.number_of_sensors):
            row = [self.sensor_handler.get_log_sample(sensor_id, i).trig_state == SensorTrigState.TRIG for i in window]
            clean = list(row)
            for k in range(1, len(row) - 1):
                if row[k - 1] == row[k + 1] != row[k]:
                    clean[k] = row[k - 1]
            rows.append(clean)
        return rows

    def _first_raw_trig_sensor(self, rows):
        """6. The sensor that was blocked first, from the raw samples (None if both at the same sample or none)."""
        first0, first1 = [row.index(True) if True in row else None for row in rows]
        if first0 is None and first1 is None:
            return None
        if first1 is None:
            return 0
        if first0 is None:
            return 1
        if first0 == first1:
            return None
        return 0 if first0 < first1 else 1

    def _sequence_path(self, rows):
        """The combined states in order, with repeats removed."""
        path = []
        for st in zip(*[[int(v) for v in row] for row in rows]):
            if not path or path[-1] != st:
                path.append(st)
        return path

    def _classify(self, path):
        """5. Direction from the sequence. Returns (MovingDirection or None for PEEK, reason)."""
        if self.BOTH not in path:
            return MovingDirection.INVALID, "both sensors were never blocked at the same time"
        i = path.index(self.BOTH)
        j = len(path) - 1 - path[::-1].index(self.BOTH)
        came = path[i - 1] if i > 0 else self.FREE
        left = path[j + 1] if j + 1 < len(path) else self.FREE
        if came == self.FREE or left == self.FREE:
            return MovingDirection.INVALID, "both sensors changed in the same sample"
        if came == left:
            return None, "peek: in and out on the same side"
        return (MovingDirection.EXIT if came == self.ONLY0 else MovingDirection.ENTRY), "ok"

    MIN_SPLIT_GAP_S = 0.5   # both beams free at least this long between two passages in the same logged window

    def _segments(self, rows):
        """Splits the logged window where both beams have been free for at least MIN_SPLIT_GAP_S. A shorter pause
        (the flap swinging back, a cat that hesitates) stays part of the same passage. Returns the (start, end)
        sample ranges (end exclusive) of the parts in which a beam was blocked."""
        min_gap = max(1, math.ceil(self.MIN_SPLIT_GAP_S * self.readout_frequency))
        segments, start, last_busy, free_run = [], None, None, 0
        for k in range(len(rows[0])):
            if any(row[k] for row in rows):
                if start is None:
                    start = k
                elif free_run >= min_gap:
                    segments.append((start, last_busy + 1))
                    start = k
                last_busy, free_run = k, 0
            else:
                free_run += 1
        if start is not None:
            segments.append((start, last_busy + 1))
        return segments

    def _segment_timestamp(self, window, end):
        """Observation time of a part: its last raw sample where a beam was blocked (as before)."""
        i = window[end - 1]
        return max(self.sensor_handler.get_log_sample(s, i).timestamp for s in range(self.number_of_sensors))

    def evaluate_logs(self):
        window = self._raw_window()
        rows = self._raw_trig_rows(window)
        whole = self._sequence_path(rows)
        self.sequence_path = ">".join(f"{a}{b}" for a, b in whole)
        self.first_trig_sensor_id = self._first_raw_trig_sensor(rows)
        segments = self._segments(rows)
        logging.info("samples %d-%d, first trig (raw): sensor %s, path %s, %d part(s)",
                     window.start, window.stop - 1, self.first_trig_sensor_id, self.sequence_path, len(segments))
        if DEBUG:
            for k, i in enumerate(window):
                logging.debug("%d | %d %d", self.sensor_handler.get_log_sample(0, i).timestamp,
                              int(rows[0][k]), int(rows[1][k]))
        if not segments:
            logging.warning("no blocked beam in the logged window: nothing to store")
            return

        # Each part on its own: (direction or None for PEEK, reason, timestamp, path, first trig sensor)
        parts = []
        for a, b in segments:
            part_rows = [row[a:b] for row in rows]
            path = self._sequence_path(part_rows)
            direction, reason = self._classify(path)
            parts.append((direction, reason, self._segment_timestamp(window, b), path,
                          self._first_raw_trig_sensor(part_rows)))
        self.latest_trig_timestamp = parts[-1][2]

        # No part where both beams were blocked at the same time: one INVALID for the window, as before
        if not any(self.BOTH in p[3] for p in parts):
            logging.info("INVALID: detected moving direction (%s, path %s)", parts[0][1], self.sequence_path)
            self._write_to_database(self.latest_trig_timestamp, MovingDirection.INVALID)
            return

        events = []
        for direction, reason, timestamp, path, first in parts:
            text = ">".join(f"{a}{b}" for a, b in path)
            if self.BOTH not in path:
                # a blip next to a real passage (the flap swinging, a sniff at one sensor): not an observation
                logging.info("ignored part (%s): %s", reason, text)
                continue
            if direction is None:
                logging.info("not a passage (%s): %s", reason, text)
                events.append("PEEK")
                continue
            if direction != MovingDirection.INVALID and first is not None \
                    and first != (0 if direction == MovingDirection.EXIT else 1):
                logging.info("note: sensor %d was blocked first, before the passage itself", first)
            logging.info("%s: detected moving direction (%s, path %s)", direction.name, reason, text)
            if direction in (MovingDirection.ENTRY, MovingDirection.EXIT):
                if direction == self.last_valid_direction:
                    events.append(f"two {direction.name} in a row")
                self.last_valid_direction = direction
            self._write_to_database(timestamp, direction)
        if events:
            self._debug_event(" + ".join(events))    # one debug dump per window, even if it held several events

    # ---------- Debug buffer (v1.6) ----------
    def _debug_event(self, title):
        """Writes the debug lines from the last DEBUG_BUFFER_SECONDS to debug.log, and schedules the lines after
        the event to be written DEBUG_FOLLOWUP_SECONDS later (the sensors are free at this point: the passage has
        just been evaluated after 5 s without trigs)."""
        if debug_buffer is None:
            logging.info("Event: %s (debug.log is written live)", title)
            return
        if self.debug_followup_at is not None:      # an earlier event is still waiting for its lines after
            debug_buffer.dump(f"after {self.debug_followup_title}")
        n = debug_buffer.dump(f"before {title}")
        logging.info("Event: %s, %d debug lines written to debug.log, the lines after follow in %d s",
                     title, n, DEBUG_FOLLOWUP_SECONDS)
        self.debug_followup_at = time.monotonic() + DEBUG_FOLLOWUP_SECONDS
        self.debug_followup_title = title

    def _check_debug_followup(self):
        """DEBUG_FOLLOWUP_SECONDS after an event: write the lines since then, once both sensors are free (NO_TRIG)."""
        if self.debug_followup_at is None or time.monotonic() < self.debug_followup_at:
            return
        if self.update_sensors_state() != SensorsState.NO_TRIG:
            return                              # a sensor is blocked right now: wait until both are free
        n = debug_buffer.dump(f"after {self.debug_followup_title}")
        logging.info("Event: %s, %d debug lines after it written to debug.log", self.debug_followup_title, n)
        self.debug_followup_at = None

    def _load_last_valid_direction(self):
        """The last stored ENTRY/EXIT, so two in a row are spotted also across a restart."""
        try:
            conn = db_connect()
            try:
                cur = conn.cursor()
                cur.execute("SELECT moving_direction FROM observations WHERE moving_direction IN ('ENTRY', 'EXIT') "
                            "ORDER BY timestamp DESC LIMIT 1")
                row = cur.fetchone()
                cur.close()
            finally:
                conn.close()
            return MovingDirection(row[0]) if row else None
        except Exception as e:
            logging.warning("Could not read the last stored direction (%s): two in a row is checked from the next passage", e)
            return None

    def _write_to_database(self, timestamp, direction):
        # handed to ObservationWriter: written in its own thread and kept (also on disk) if the database is down
        if not timestamp:
            logging.error("No timestamp for %s: not stored", direction.name)
            return
        self.identified_moving_direction = [timestamp, direction]
        self.writer.add(timestamp, direction.name)
        logging.info("DB: %s %d queued for writing", direction.name, timestamp)

    def clear_log_memory(self):
        # reset sensor handler buffers
        self.sensor_handler.reset()
        
        # reset variables
        self.first_trig_sensor_id = None
        self.latest_trig_timestamp = 0
        self.sequence_path = ""

        # reset counters
        self.current_index_counter = 0
        self.next_index_counter = 0

        # reset indices
        self.log_start_index = 0
        self.log_stop_index = 0
        self.logging_started = None

        # clear evaluation results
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
