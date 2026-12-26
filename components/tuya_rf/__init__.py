from esphome import automation, pins
import esphome.codegen as cg
from esphome.components import remote_base
import esphome.config_validation as cv
from esphome.const import (
    CONF_BUFFER_SIZE,
    CONF_DUMP,
    CONF_DURATION,
    CONF_FILTER,
    CONF_FREQUENCY,
    CONF_FROM,
    CONF_ID,
    CONF_INVERTED,
    CONF_MODE,
    CONF_OPEN_DRAIN,
    CONF_PULLDOWN,
    CONF_PULLUP,
    CONF_STEP,
    CONF_TO,
    CONF_TOLERANCE,
    CONF_TYPE,
    CONF_VALUE,
)
from esphome.core import TimePeriod

CONF_RECEIVER_DISABLED = "receiver_disabled"
CONF_RX_PIN = "rx_pin"
CONF_TX_PIN = "tx_pin"
CONF_START_PULSE_MIN = "start_pulse_min"
CONF_START_PULSE_MAX = "start_pulse_max"
CONF_END_PULSE = "end_pulse"
CONF_SCLK_PIN = "sclk_pin"
CONF_MOSI_PIN = "mosi_pin"
CONF_CSB_PIN = "csb_pin"
CONF_FCSB_PIN = "fcsb_pin"
CONF_RECEIVER_ID = "receiver_id"
CONF_MIN_REPEATS = "min_repeats"
CONF_MIN_SNR = "min_snr"
CONF_WAIT_FOR_QUIET = "wait_for_quiet"
CONF_BANDWIDTH = "bandwidth"
CONF_SHORT_PULSES = "short_pulses"
CONF_TUNE = "tune"


AUTO_LOAD = ["remote_base"]
DEPENDENCIES = ["libretiny"]

tuya_rf_ns = cg.esphome_ns.namespace("tuya_rf")
remote_base_ns = cg.esphome_ns.namespace("remote_base")

ToleranceMode = remote_base_ns.enum("ToleranceMode")

TYPE_PERCENTAGE = "percentage"
TYPE_TIME = "time"

TOLERANCE_MODE = {
    TYPE_PERCENTAGE: ToleranceMode.TOLERANCE_MODE_PERCENTAGE,
    TYPE_TIME: ToleranceMode.TOLERANCE_MODE_TIME,
}

TOLERANCE_SCHEMA = cv.typed_schema(
    {
        TYPE_PERCENTAGE: cv.Schema({cv.Required(CONF_VALUE): cv.All(cv.percentage_int, cv.uint32_t)}),
        TYPE_TIME: cv.Schema(
            {
                cv.Required(CONF_VALUE): cv.All(
                    cv.positive_time_period_microseconds,
                    cv.Range(max=TimePeriod(microseconds=4294967295)),
                )
            }
        ),
    },
    lower=True,
    enum=TOLERANCE_MODE,
)

TuyaRfComponent = tuya_rf_ns.class_(
    "TuyaRfComponent", remote_base.RemoteReceiverBase, remote_base.RemoteTransmitterBase, cg.Component
)

TurnOffReceiverAction = tuya_rf_ns.class_("TurnOffReceiverAction", automation.Action)
TurnOnReceiverAction = tuya_rf_ns.class_("TurnOnReceiverAction", automation.Action)
SetFrequencyAction = tuya_rf_ns.class_("SetFrequencyAction", automation.Action)
FindFrequencyAction = tuya_rf_ns.class_("FindFrequencyAction", automation.Action)

TUYA_RF_ACTION_SCHEMA = cv.Schema(
    {
        cv.GenerateID(CONF_RECEIVER_ID): cv.use_id(TuyaRfComponent),
    }
)


@automation.register_action("tuya_rf.turn_on_receiver", TurnOnReceiverAction, TUYA_RF_ACTION_SCHEMA, synchronous=True)
async def tuya_rf_turn_on_receiver_to_code(config, action_id, template_arg, args):
    paren = await cg.get_variable(config[CONF_RECEIVER_ID])
    return cg.new_Pvariable(action_id, template_arg, paren)


@automation.register_action("tuya_rf.turn_off_receiver", TurnOffReceiverAction, TUYA_RF_ACTION_SCHEMA, synchronous=True)
async def tuya_rf_turn_off_receiver_to_code(config, action_id, template_arg, args):
    paren = await cg.get_variable(config[CONF_RECEIVER_ID])
    return cg.new_Pvariable(action_id, template_arg, paren)


# Frequency bands supported by the CMT2300A (AN199 table 3)
FREQUENCY_BANDS = [
    (126.33e6, 170e6),
    (189.5e6, 340e6),
    (379e6, 510e6),
    (758e6, 1020e6),
]


def validate_frequency(value):
    value = cv.frequency(value)
    if not any(low <= value <= high for low, high in FREQUENCY_BANDS):
        bands = ", ".join(f"{low / 1e6:g}-{high / 1e6:g}MHz" for low, high in FREQUENCY_BANDS)
        raise cv.Invalid(f"Frequency must be in one of these bands: {bands}")
    return value


@automation.register_action(
    "tuya_rf.set_frequency",
    SetFrequencyAction,
    TUYA_RF_ACTION_SCHEMA.extend({cv.Required(CONF_FREQUENCY): cv.templatable(validate_frequency)}),
    synchronous=True,
)
async def tuya_rf_set_frequency_to_code(config, action_id, template_arg, args):
    paren = await cg.get_variable(config[CONF_RECEIVER_ID])
    var = cg.new_Pvariable(action_id, template_arg, paren)
    frequency = config[CONF_FREQUENCY]
    if not cg.is_template(frequency):
        frequency = int(round(frequency))
    template_ = await cg.templatable(frequency, args, cg.uint32)
    cg.add(var.set_frequency(template_))
    return var


# One look at a frequency takes FrequencyScan::STEP_MS (tuya_rf_signal.h); the steps are
# limited by FrequencyScan::MAX_STEPS (tuya_rf_signal.h).
FIND_STEP_MS = 27
FIND_MAX_STEPS = 100


def validate_find_range(config):
    """The range must be one the radio can sweep, and be swept at least twice."""
    start, end, step = config[CONF_FROM], config[CONF_TO], config[CONF_STEP]
    if end <= start:
        raise cv.Invalid("'to' must be above 'from'", [CONF_TO])
    if step < 1:
        raise cv.Invalid("'step' must be above 0", [CONF_STEP])
    if not any(low <= start and end <= high for low, high in FREQUENCY_BANDS):
        raise cv.Invalid("'from' and 'to' must be in the same band", [CONF_TO])
    # Whole Hz, as the component counts them.
    steps = (int(round(end)) - int(round(start))) // int(round(step)) + 1
    if steps < 8:
        raise cv.Invalid(
            f"{steps} steps are too few, it takes at least 8 to tell a remote from the noise: widen the range"
            " or make 'step' smaller",
            [CONF_STEP],
        )
    if steps > FIND_MAX_STEPS:
        raise cv.Invalid(
            f"{steps} steps are too many, at most {FIND_MAX_STEPS} are possible: make 'step' larger", [CONF_STEP]
        )
    shortest = 2 * steps * FIND_STEP_MS
    if config[CONF_DURATION].total_milliseconds < shortest:
        raise cv.Invalid(f"{steps} steps need a duration of at least {shortest}ms", [CONF_DURATION])
    return config


@automation.register_action(
    "tuya_rf.find_frequency",
    FindFrequencyAction,
    cv.All(
        TUYA_RF_ACTION_SCHEMA.extend(
            {
                cv.Optional(CONF_FROM, default="433.0MHz"): validate_frequency,
                cv.Optional(CONF_TO, default="434.8MHz"): validate_frequency,
                cv.Optional(CONF_STEP, default="100kHz"): cv.frequency,
                cv.Optional(CONF_DURATION, default="8s"): cv.All(
                    cv.positive_time_period_milliseconds,
                    cv.Range(max=TimePeriod(seconds=60)),
                ),
                cv.Optional(CONF_TUNE, default=True): cv.boolean,
            }
        ),
        validate_find_range,
    ),
    synchronous=True,
)
async def tuya_rf_find_frequency_to_code(config, action_id, template_arg, args):
    paren = await cg.get_variable(config[CONF_RECEIVER_ID])
    var = cg.new_Pvariable(action_id, template_arg, paren)
    cg.add(var.set_range(*(int(round(config[key])) for key in (CONF_FROM, CONF_TO, CONF_STEP))))
    cg.add(var.set_duration(config[CONF_DURATION]))
    cg.add(var.set_tune(config[CONF_TUNE]))
    return var


def validate_tolerance(value):
    if isinstance(value, dict):
        return TOLERANCE_SCHEMA(value)

    if "%" in str(value):
        type_ = TYPE_PERCENTAGE
    else:
        try:
            cv.positive_time_period_microseconds(value)
            type_ = TYPE_TIME
        except cv.Invalid as exc:
            raise cv.Invalid(
                "Tolerance must be a percentage or time. Configurations made before 2024.5.0 treated the value as a percentage."
            ) from exc

    return TOLERANCE_SCHEMA(
        {
            CONF_VALUE: value,
            CONF_TYPE: type_,
        }
    )


def spi_pin_schema(value):
    """Output pin for the bit-banged SPI. The driver uses only the pin number
    (cmt_spi3.c), so options it would silently ignore are rejected."""
    value = pins.internal_gpio_output_pin_schema(value)
    if value.get(CONF_INVERTED):
        raise cv.Invalid("not supported on the SPI pins: only the pin number is used", [CONF_INVERTED])
    mode = value.get(CONF_MODE, {})
    for flag in (CONF_PULLUP, CONF_PULLDOWN, CONF_OPEN_DRAIN):
        if mode.get(flag):
            raise cv.Invalid("not supported on the SPI pins: only the pin number is used", [CONF_MODE, flag])
    return value


def validate_pulses(config):
    """The receive filter needs start_pulse_min < start_pulse_max < end_pulse."""
    shortest, end = config[CONF_START_PULSE_MIN], config[CONF_END_PULSE]
    if CONF_START_PULSE_MAX not in config:
        if end.total_microseconds <= shortest.total_microseconds + 1:
            raise cv.Invalid(f"end_pulse ({end}) must be greater than start_pulse_min ({shortest})", [CONF_END_PULSE])
        # Any gap that does not end the press separates two frames.
        longest = cv.positive_time_period_microseconds(f"{end.total_microseconds - 1}us")
        config = {**config, CONF_START_PULSE_MAX: longest}
    longest = config[CONF_START_PULSE_MAX]
    if longest <= shortest:
        raise cv.Invalid(
            f"start_pulse_max must be greater than start_pulse_min: {longest} is not more than {shortest}",
            [CONF_START_PULSE_MAX],
        )
    if end <= longest:
        raise cv.Invalid(
            f"end_pulse must be greater than start_pulse_max: {end} is not more than {longest}", [CONF_END_PULSE]
        )
    return config


# MULTI_CONF will be possible once the cmt2300a code is refactored
# to use different spi pins for each instance
# MULTI_CONF = True
CONFIG_SCHEMA = cv.All(
    remote_base.validate_triggers(
        cv.Schema(
            {
                cv.GenerateID(): cv.declare_id(TuyaRfComponent),
                cv.Optional(CONF_SCLK_PIN, default="P14"): spi_pin_schema,
                cv.Optional(CONF_MOSI_PIN, default="P16"): spi_pin_schema,
                cv.Optional(CONF_CSB_PIN, default="P6"): spi_pin_schema,
                cv.Optional(CONF_FCSB_PIN, default="P26"): spi_pin_schema,
                cv.Optional(CONF_TX_PIN, default="P20"): cv.All(pins.internal_gpio_output_pin_schema),
                cv.Optional(CONF_RX_PIN, default="P22"): cv.All(pins.internal_gpio_input_pin_schema),
                cv.Optional(CONF_RECEIVER_DISABLED, default=False): cv.boolean,
                cv.Optional(CONF_FREQUENCY, default="433.92MHz"): validate_frequency,
                cv.Optional(CONF_DUMP, default=[]): remote_base.validate_dumpers,
                cv.Optional(CONF_TOLERANCE, default="25%"): validate_tolerance,
                # Entries of 4 bytes each (not bytes, unlike remote_receiver); the receive
                # loop needs room for a frame plus its overflow margin.
                cv.Optional(CONF_BUFFER_SIZE, default="1000b"): cv.All(cv.validate_bytes, cv.int_range(min=64)),
                cv.Optional(CONF_FILTER, default="50us"): cv.All(
                    cv.positive_time_period_microseconds,
                    # Longer ones would drop the pulses of every remote.
                    cv.Range(max=TimePeriod(microseconds=1000)),
                ),
                cv.Optional(CONF_START_PULSE_MIN, default="6000us"): cv.All(
                    cv.positive_time_period_microseconds,
                    cv.Range(max=TimePeriod(microseconds=4294967295)),
                ),
                cv.Optional(CONF_START_PULSE_MAX): cv.All(
                    cv.positive_time_period_microseconds,
                    cv.Range(max=TimePeriod(microseconds=4294967295)),
                ),
                cv.Optional(CONF_END_PULSE, default="50ms"): cv.All(
                    cv.positive_time_period_microseconds,
                    cv.Range(max=TimePeriod(microseconds=4294967295)),
                ),
                cv.Optional(CONF_MIN_REPEATS, default=1): cv.int_range(min=1, max=10),
                cv.Optional(CONF_MIN_SNR, default="0dB"): cv.All(cv.decibel, cv.float_range(min=0, max=60)),
                cv.Optional(CONF_BANDWIDTH, default="100kHz"): cv.All(cv.frequency, cv.one_of(50e3, 100e3, 200e3)),
                cv.Optional(CONF_SHORT_PULSES, default=False): cv.boolean,
                cv.Optional(CONF_WAIT_FOR_QUIET, default="200ms"): cv.All(
                    cv.positive_time_period_milliseconds,
                    # Nothing else runs meanwhile.
                    cv.Range(max=TimePeriod(milliseconds=1000)),
                ),
            }
        ).extend(cv.COMPONENT_SCHEMA)
    ),
    validate_pulses,
)


# Newer ESPHome versions size the listener and dumper tables at code generation and
# refuse a registration that did not go through these helpers (a static_assert in
# remote_base.h); older ones have no helpers.
def add_dumper(var, dumper):
    if hasattr(remote_base, "add_dumper"):
        remote_base.add_dumper(var, dumper)
    else:
        cg.add(var.register_dumper(dumper))


def add_listener(var, listener):
    if hasattr(remote_base, "add_listener"):
        remote_base.add_listener(var, listener)
    else:
        cg.add(var.register_listener(listener))


async def to_code(config):
    sclk_pin = await cg.gpio_pin_expression(config[CONF_SCLK_PIN])
    mosi_pin = await cg.gpio_pin_expression(config[CONF_MOSI_PIN])
    csb_pin = await cg.gpio_pin_expression(config[CONF_CSB_PIN])
    fcsb_pin = await cg.gpio_pin_expression(config[CONF_FCSB_PIN])
    rx_pin = await cg.gpio_pin_expression(config[CONF_RX_PIN])
    tx_pin = await cg.gpio_pin_expression(config[CONF_TX_PIN])
    var = cg.new_Pvariable(config[CONF_ID], sclk_pin, mosi_pin, csb_pin, fcsb_pin, tx_pin, rx_pin)
    # await cg.register_component(var, config)
    dumpers = await remote_base.build_dumpers(config[CONF_DUMP])
    for dumper in dumpers:
        add_dumper(var, dumper)

    triggers = await remote_base.build_triggers(config)
    for trigger in triggers:
        add_listener(var, trigger)
    await cg.register_component(var, config)

    cg.add(var.set_tolerance(config[CONF_TOLERANCE][CONF_VALUE], config[CONF_TOLERANCE][CONF_TYPE]))
    cg.add(var.set_receiver_disabled(config[CONF_RECEIVER_DISABLED]))
    cg.add(var.set_buffer_size(config[CONF_BUFFER_SIZE]))
    cg.add(var.set_filter_us(config[CONF_FILTER]))
    cg.add(var.set_start_pulse_min_us(config[CONF_START_PULSE_MIN]))
    cg.add(var.set_start_pulse_max_us(config[CONF_START_PULSE_MAX]))
    cg.add(var.set_end_pulse_us(config[CONF_END_PULSE]))
    cg.add(var.set_min_repeats(config[CONF_MIN_REPEATS]))
    cg.add(var.set_min_snr(int(round(config[CONF_MIN_SNR]))))
    cg.add(var.set_bandwidth(int(config[CONF_BANDWIDTH] / 1000)))
    cg.add(var.set_short_pulses(config[CONF_SHORT_PULSES]))
    cg.add(var.set_wait_for_quiet(config[CONF_WAIT_FOR_QUIET]))
    cg.add(var.set_initial_frequency(int(round(config[CONF_FREQUENCY]))))
