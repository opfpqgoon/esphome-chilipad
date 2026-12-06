import esphome.codegen as cg
from esphome import pins
from esphome.components import climate, esp32
import esphome.config_validation as cv

DEPENDENCIES = ["esp32"]

CONF_BUTTON_PIN = "button_pin"
CONF_PANEL_BUTTON_INPUT_PIN = "panel_button_input_pin"
CONF_DISPLAY_STB_PIN = "display_stb_pin"
CONF_DISPLAY_CLK_PIN = "display_clk_pin"
CONF_DISPLAY_DIO_PIN = "display_dio_pin"

PIN_OPTIONS = (
    CONF_BUTTON_PIN,
    CONF_PANEL_BUTTON_INPUT_PIN,
    CONF_DISPLAY_STB_PIN,
    CONF_DISPLAY_CLK_PIN,
    CONF_DISPLAY_DIO_PIN,
)

ChilipadClimate = cg.esphome_ns.namespace("chilipad").class_(
    "ChilipadClimate", climate.Climate, cg.Component
)


def validate_pins(config):
    used = set()
    for option in PIN_OPTIONS:
        if option not in config:
            continue
        pin = config[option]
        if pin.get("inverted", False):
            raise cv.Invalid("Chilipad signals require non-inverted GPIOs", [option])
        if option != CONF_BUTTON_PIN and pin["mode"].get("output", False):
            raise cv.Invalid("Panel and display GPIOs must be input-only", [option])
        if pin["number"] in used:
            raise cv.Invalid("Each Chilipad signal needs its own GPIO", [option])
        used.add(pin["number"])
    if config[CONF_BUTTON_PIN]["mode"].get("open_drain", False):
        raise cv.Invalid(
            "The isolated button output requires push-pull mode", [CONF_BUTTON_PIN]
        )
    return config


CONFIG_SCHEMA = cv.All(
    climate.climate_schema(ChilipadClimate)
    .extend(
        {
            cv.Required(CONF_BUTTON_PIN): pins.internal_gpio_output_pin_schema,
            cv.Optional(CONF_PANEL_BUTTON_INPUT_PIN): pins.internal_gpio_input_pin_schema,
            cv.Required(CONF_DISPLAY_STB_PIN): pins.internal_gpio_input_pin_schema,
            cv.Required(CONF_DISPLAY_CLK_PIN): pins.internal_gpio_input_pin_schema,
            cv.Required(CONF_DISPLAY_DIO_PIN): pins.internal_gpio_input_pin_schema,
        }
    )
    .extend(cv.COMPONENT_SCHEMA),
    cv.only_on_esp32,
    cv.only_with_framework("esp-idf"),
    validate_pins,
)


async def to_code(config):
    esp32.include_builtin_idf_component("esp_driver_rmt")
    var = await climate.new_climate(config)
    await cg.register_component(var, config)
    for option in PIN_OPTIONS:
        if option not in config:
            continue
        pin = await cg.gpio_pin_expression(config[option])
        cg.add(getattr(var, f"set_{option}")(pin))
