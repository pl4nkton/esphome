from esphome import pins
import esphome.codegen as cg
from esphome.components import i2c, sensor
import esphome.config_validation as cv
from esphome.const import (
    CONF_ADDRESS,
    CONF_ENABLE_PIN,
    CONF_TIMEOUT,
    ICON_ARROW_EXPAND_VERTICAL,
    STATE_CLASS_MEASUREMENT,
    UNIT_METER,
)

DEPENDENCIES = ["i2c"]

vl53l0x_st_ns = cg.esphome_ns.namespace("vl53l0x_st")
VL53L0XSTSensor = vl53l0x_st_ns.class_(
    "VL53L0XSTSensor", sensor.Sensor, cg.PollingComponent, i2c.I2CDevice
)

CONF_SIGNAL_RATE_LIMIT = "signal_rate_limit"
CONF_LONG_RANGE = "long_range"
CONF_TIMING_BUDGET = "timing_budget"
CONF_OFFSET_CALIBRATION = "offset_calibration"
CONF_CROSSTALK_COMPENSATION = "crosstalk_compensation"
CONF_XTALK_CALIBRATION_DISTANCE = "xtalk_calibration_distance"
CONF_OFFSET_CALIBRATION_DISTANCE = "offset_calibration_distance"


def check_timeout(value):
    value = cv.positive_time_period_microseconds(value)
    if value.total_seconds > 60:
        raise cv.Invalid("Maximum timeout can not be greater than 60 seconds")
    return value


CONFIG_SCHEMA = cv.All(
    sensor.sensor_schema(
        VL53L0XSTSensor,
        unit_of_measurement=UNIT_METER,
        icon=ICON_ARROW_EXPAND_VERTICAL,
        accuracy_decimals=2,
        state_class=STATE_CLASS_MEASUREMENT,
    )
    .extend(
        {
            cv.Optional(CONF_SIGNAL_RATE_LIMIT, default=0.25): cv.float_range(
                min=0.0, max=512.0, min_included=False, max_included=False
            ),
            cv.Optional(CONF_LONG_RANGE, default=False): cv.boolean,
            cv.Optional(CONF_TIMEOUT, default="10ms"): check_timeout,
            cv.Optional(CONF_ENABLE_PIN): pins.gpio_output_pin_schema,
            cv.Optional(CONF_TIMING_BUDGET): cv.All(
                cv.positive_time_period_microseconds,
                cv.Range(
                    min=cv.TimePeriod(microseconds=20000),
                    max=cv.TimePeriod(microseconds=4294967295),
                ),
            ),
            cv.Optional(CONF_OFFSET_CALIBRATION, default=0): cv.int_range(
                min=-512000, max=511000
            ),
            cv.Optional(CONF_CROSSTALK_COMPENSATION, default=0.0): cv.float_range(
                min=0.0, max=10.0
            ),
            cv.Optional(CONF_XTALK_CALIBRATION_DISTANCE): cv.int_range(
                min=50, max=2000
            ),
            cv.Optional(CONF_OFFSET_CALIBRATION_DISTANCE): cv.int_range(
                min=50, max=2000
            ),
        }
    )
    .extend(cv.polling_component_schema("60s"))
    .extend(i2c.i2c_device_schema(0x29)),
)


async def to_code(config):
    var = await sensor.new_sensor(config)
    await cg.register_component(var, config)

    cg.add(var.set_boot_timeout_ms(config[CONF_TIMEOUT].total_milliseconds))
    cg.add(var.set_signal_rate_limit(config[CONF_SIGNAL_RATE_LIMIT]))
    cg.add(var.set_long_range(config[CONF_LONG_RANGE]))
    cg.add(var.set_offset_calibration_um(config[CONF_OFFSET_CALIBRATION]))
    cg.add(var.set_crosstalk_compensation(config[CONF_CROSSTALK_COMPENSATION]))
    if xtalk_cal_distance := config.get(CONF_XTALK_CALIBRATION_DISTANCE):
        cg.add(var.set_xtalk_calibration_distance_mm(xtalk_cal_distance))
    if offset_cal_distance := config.get(CONF_OFFSET_CALIBRATION_DISTANCE):
        cg.add(var.set_offset_calibration_distance_mm(offset_cal_distance))

    if CONF_ENABLE_PIN in config:
        enable = await cg.gpio_pin_expression(config[CONF_ENABLE_PIN])
        cg.add(var.set_enable_pin(enable))

    if timing_budget := config.get(CONF_TIMING_BUDGET):
        cg.add(var.set_timing_budget_us(timing_budget.total_microseconds))

    await i2c.register_i2c_device(var, config)
