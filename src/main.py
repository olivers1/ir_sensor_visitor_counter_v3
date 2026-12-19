import os
import math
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
from secrets import db_user, db_password, db_name


# ---------------------------------------------------------------------------
# Version (major.minor). Major = bigger changes that affect how passages are detected, minor = small adjustments.
# Claude keeps this number up to date at every change and adds a line to the history below.
# ---------------------------------------------------------------------------
VERSION = "v2.0"
# History:
#   v1.0  original code (12 Hz, 4 samples in a row, fixed buffer sizes)
#   v2.0  2026-12-19  sampling 50 Hz with fixed period, debounce in milliseconds (60 ms), buffer sizes in seconds,
#                     AnalogIn created once, per-sample debug logging only while a sensor is trigged, sampling stats in info.log,
#                     version number added


# ---------------------------------------------------------------------------
# Sampling settings (all timing is specified in time, not in number of samples)
# ---------------------------------------------------------------------------
SAMPLE_HZ = 50              # sensor read frequency. Raise to 100 if the stats line in info.log shows the Pi keeps up
DEBOUNCE_MS = 60            # a sensor must show the same state this long to count as trigged / not trigged
BUFFER_SECONDS = 300        # idle sample buffer is cleared after this many seconds without any trig
GROW_SECONDS = 20           # the sample buffer grows with this many seconds of samples at a time
LOG_ALL_SAMPLES = False     # True = write every sample to debug.log. False = only while a sensor is trigged or logging is active
STATS_INTERVAL_S = 60       # how often the measured sampling rate is written to info.log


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
    level=logging.DEBUG, handlers=[console, file_handler_debug, file_handler_info],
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
        self.analog_in = AnalogIn(mcp, mcp_channel)     # created once, not at every read
        
    def get_sensor_data(self):
        # read sensor value and timestamp
        value = self.analog_in.value
        timestamp = round(time.time()*1000)
        
        # evaluate readout value to determine if sensor was trigged (blocked)
        trig_state = SensorTrigState.NO_TRIG
        if(value < self.sensor_trig_threshold):   # detect sensor trig. below threshold == trig, above threshold = no trig
            trig_state = SensorTrigState.TRIG    # trig detected
        else:
            trig_state = SensorTrigState.NO_TRIG  # no trig detected
        return value, timestamp, trig_state
    

class SensorHandler:
    def __init__(self, number_of_sensors: int, num_sample_columns: int, num_consecutive_trigs, grow_columns: int = 200):
        self.number_of_sensors = number_of_sensors
        self.grow_columns = grow_columns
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
                new_columns = self.create_log_sample_array(self.number_of_sensors, self.grow_columns)     # create extra columns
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


class MovementDirection(Enum):
    ENTRY = "ENTRY"
    EXIT = "EXIT"
    INVALID = "INVALID"


class TrigEvaluationManager:
    def __init__(self):
        self.sensor_trig_threshold = 1000   # sensor digital value (0 - 65535) to represent IR-sensor detection, a value below threshold means sensor is trigged/blocked
        self.number_of_sensors = 2
        self.sensors = []   # list containing all sensors
        self.readout_frequency = SAMPLE_HZ  # Hz, see SAMPLE_HZ at the top of the file
        self.initial_num_sample_columns = GROW_SECONDS * self.readout_frequency  # specifies number of columns for the initial log array
        self.max_index_counter = BUFFER_SECONDS * self.readout_frequency  # maximum number of colums (length) om sample array
        self.current_index_counter = 0  # current index of sensor_log_sample_array
        self.next_index_counter = 0     # next index of sensor_log_sample_array 
        # number of samples in a row that must agree to count as a trig, calculated from DEBOUNCE_MS (at least 2)
        self.num_consecutive_trigs = max(2, math.ceil(DEBOUNCE_MS / 1000 * self.readout_frequency))
        self.sensor_handler = SensorHandler(self.number_of_sensors, self.initial_num_sample_columns, self.num_consecutive_trigs,
                                            grow_columns=GROW_SECONDS * self.readout_frequency)
        self.skip_lateness_check = False    # set when something slow (database write) has stopped the sampling on purpose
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
        self.identified_movement_direction = []
        self.all_sensors_trigged_simultaniously = False     # keeps track of if both sensors were trigged at the same any time during logging. Used for validating the _detect_movement_direction() 

    def run(self):
        for sensor_id in range(self.number_of_sensors):
            self.sensors.append(IrSensor(sensor_id, self.sensor_trig_threshold))

        logging.info("sampling at %d Hz, debounce %d ms = %d samples in a row", self.readout_frequency, DEBOUNCE_MS, self.num_consecutive_trigs)

        period = 1.0 / self.readout_frequency
        next_tick = time.monotonic()
        stats_start = next_tick
        stats_samples = 0
        stats_late = 0
        stats_max_late = 0.0

        while(True):
            for sensor_id, sensor in enumerate(self.sensors):
                self.next_index_counter = self.sensor_handler.register_log_sample(sensor_id, *sensor.get_sensor_data())    # '*' unpacks the tuple returned from the function call
            
            self.current_index_counter = self.next_index_counter - 1
            stats_samples += 1

            if self._should_log_samples():
                for sensor_id, sensor in enumerate(self.sensors):
                    sample = self.sensor_handler.get_log_sample(sensor_id, self.current_index_counter)
                    logging.debug("sensor_id, list_index: (%d, %d)", sensor_id, self.current_index_counter)
                    logging.debug("%s | %d | %d", sample.trig_state.name, sample.timestamp, sample.value)
            
            # start adding samples to the consecutive_trigs array and analyse it when number of samples exceeds size of the consecutive_trigs array
            if(self.current_index_counter >= self.num_consecutive_trigs - 1):
                self.verify_sensor_trig_states()
            
            self.update_logging_state()
            if self._should_log_samples():
                logging.debug("current_state: %s", self.current_state.name)

            # fixed sampling period: the time spent above is subtracted from the wait, so the rate stays at SAMPLE_HZ
            next_tick += period
            delay = next_tick - time.monotonic()
            if self.skip_lateness_check:
                # a database write (or similar) has blocked on purpose: start a new schedule, do not try to catch up
                self.skip_lateness_check = False
                next_tick = time.monotonic()
            elif delay > 0:
                time.sleep(delay)
            else:
                stats_late += 1
                stats_max_late = max(stats_max_late, -delay)
                if delay < -period:     # more than one period behind: start a new schedule instead of sampling in a burst
                    next_tick = time.monotonic()

            now = time.monotonic()
            if now - stats_start >= STATS_INTERVAL_S:
                logging.info("sampling stats: %.1f Hz measured (target %d Hz), late loops: %d, max delay: %.1f ms",
                             stats_samples / (now - stats_start), self.readout_frequency, stats_late, stats_max_late * 1000)
                stats_start, stats_samples, stats_late, stats_max_late = now, 0, 0, 0.0

    def _should_log_samples(self):
        # write per-sample debug lines only when something happens (a sensor is trigged or a logging is active), to keep the loop fast
        if LOG_ALL_SAMPLES:
            return True
        if self.current_state in (AppLoggingState.LOG_START, AppLoggingState.LOGGING, AppLoggingState.LOG_STOP):
            return True
        if self.current_index_counter < 0:
            return False
        return any(self.sensor_handler.get_log_sample(sensor_id, self.current_index_counter).trig_state == SensorTrigState.TRIG
                   for sensor_id in range(self.number_of_sensors))

    def verify_sensor_trig_states(self):
        # add samples to consecutive_trigs_array
        for sensor_id in range(self.number_of_sensors):
            for list_index in range(self.num_consecutive_trigs):
                self.sensor_handler.consecutive_trigs_array[sensor_id][list_index] = self.sensor_handler.get_log_sample(sensor_id, self.current_index_counter - ((self.num_consecutive_trigs - 1) - list_index))
  
        if LOG_ALL_SAMPLES:
            for list_index in range(self.num_consecutive_trigs):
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
        if LOG_ALL_SAMPLES:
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
            finally:
                return
            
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

        # print all conditions required for valid movement direction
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

        self._detect_movement_direction()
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

    
    def _detect_movement_direction(self):
        """
        Determines ENTRY / EXIT / INVALID based on sensor mean timestamps and if both sensors were trigged during logging state
        Assumes exactly 2 sensors.
        """
        self.identified_movement_direction.append(self.latest_trig_timestamp)   # add latest verified_sensor_trig timestamp
        # sanity checks
        if len(self.sensor_mean_values_part1) != 2 or len(self.sensor_mean_values_part2) != 2:
            self.identified_movement_direction.append(MovementDirection.INVALID)
            logging.warning("%s: invalid sensor count", self.identified_movement_direction)
            return self.identified_movement_direction

        t0, t1 = self.sensor_mean_values_part1  # fetch mean value for each of the sensors in part1
        t2, t3 = self.sensor_mean_values_part2  # fetch mean value for each of the sensors in part2
        # If one or both sensors never trigged (mean value == 0)
        if t0 == 0 or t1 == 0 or t2 == 0 or t3 == 0:
            self.identified_movement_direction.append(MovementDirection.INVALID)
            logging.info("%s: one or both sensors never trigged", self.identified_movement_direction)
            return self.identified_movement_direction
        
        # Same timestamp → ambiguous
        if abs(t0 - t1) < 1e-6 or abs(t2 - t3) < 1e-6:
            self.identified_movement_direction.append(MovementDirection.INVALID)
            logging.info("%s: sensor mean values indicates sensors were trigged at same time", self.identified_movement_direction)
            return self.identified_movement_direction
        
        # verify that all sensors were trigged at the same time, anytime during logging (overlapping sensor trig)
        if self.all_sensors_trigged_simultaniously == False:
            self.identified_movement_direction.append(MovementDirection.INVALID)
            logging.info("%s: sensors were never trigged at same time, anytime during logging", self.identified_movement_direction)
            return self.identified_movement_direction

        # direction determination
        if t0 < t1 and t2 < t3:
            expected_first = 0
            direction = MovementDirection.EXIT
        else:
            expected_first = 1
            direction = MovementDirection.ENTRY
        
        # check which sensor that trigged first during logging state
        if self.first_trig_sensor_id != expected_first:
            self.identified_movement_direction.append(MovementDirection.INVALID)
            logging.info("%s: direction mismatch, order of sensors mean values does not match the first trigged sensor", self.identified_movement_direction)
        else:
            self.identified_movement_direction.append(direction)
            logging.info("%s: detected movement direction", self.identified_movement_direction)
        
        return self.identified_movement_direction
    
    def _write_to_database(self):
        self.skip_lateness_check = True     # the write below blocks the sampling loop for a while, which is expected
        # Connect to MariaDB Platform
        logging.info("DB: connecting…")
        try:
            conn = mariadb.connect(
                user=db_user,
                password=db_password,
                host="localhost",
                port=3306,
                database=db_name,
                connect_timeout=2
            )
        except mariadb.Error as e:
            logging.error("DB: connection failed %s", e)
            sys.exit(1)

        # Get Cursor
        cur = conn.cursor()

        # write to database
        cur.execute(
            "INSERT INTO observations (timestamp, movement_direction) VALUES (?, ?)",
            (self.identified_movement_direction[0], self.identified_movement_direction[1].name))
        conn.commit()
        logging.info("DB: connected, executing insert of identified movement direction")

        # Close Connection
        conn.close()
        logging.info("DB: connection cloded")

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
        self.identified_movement_direction = []

        # reset verified trig states
        self.verified_sensor_trig_state = [SensorTrigState.UNKNOWN for _ in range(self.number_of_sensors)]
        self.prev_verified_sensor_trig_state = [SensorTrigState.UNKNOWN for _ in range(self.number_of_sensors)]

        # cancel timers
        for timer in self.countdown_timers.values():
            timer.cancel()


def main():
    logging.info("cat_observer main.py %s starting", VERSION)
    app = TrigEvaluationManager()
    app.run()

if __name__ == "__main__":
   main()