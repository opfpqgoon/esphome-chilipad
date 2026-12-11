import esphome.codegen as cg
from esphome import pins
from esphome.components import climate, esp32, uart
import esphome.config_validation as cv
from esphome.const import (
    CONF_BAUD_RATE,
    CONF_ID,
    CONF_RX_BUFFER_SIZE,
    CONF_RX_PIN,
    CONF_UART_ID,
)

DEPENDENCIES = ["esp32"]
AUTO_LOAD = ["json", "uart"]

CONF_BUTTON_PIN = "button_pin"
CONF_PANEL_BUTTON_INPUT_PIN = "panel_button_input_pin"
CONF_DISPLAY_STB_PIN = "display_stb_pin"
CONF_DISPLAY_CLK_PIN = "display_clk_pin"
CONF_DISPLAY_DIO_PIN = "display_dio_pin"
CONF_UART_RX_PIN = "uart_rx_pin"
CONF_UART_DEBUG = "uart_debug"
CONF_DOCK_UART_COMPONENT_ID = "dock_uart_component_id"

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
    for option in (*PIN_OPTIONS, CONF_UART_RX_PIN):
        if option not in config:
            continue
        pin = config[option]
        if pin.get("inverted", False):
            raise cv.Invalid("Chilipad signals require non-inverted GPIOs", [option])
        if option != CONF_BUTTON_PIN and pin["mode"].get("output", False):
            raise cv.Invalid("Chilipad input GPIOs must be input-only", [option])
        if option == CONF_PANEL_BUTTON_INPUT_PIN:
            pin["mode"].update(input=True, pullup=True, pulldown=False)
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
            cv.Exclusive(CONF_UART_RX_PIN, "dock_uart"): pins.internal_gpio_input_pin_schema,
            cv.Exclusive(CONF_UART_ID, "dock_uart"): cv.use_id(uart.UARTComponent),
            cv.Optional(CONF_UART_DEBUG, default=False): cv.boolean,
            cv.GenerateID(CONF_DOCK_UART_COMPONENT_ID): cv.declare_id(uart.IDFUARTComponent),
        }
    )
    .extend(cv.COMPONENT_SCHEMA),
    cv.only_on_esp32,
    cv.only_with_framework("esp-idf"),
    validate_pins,
)


def FINAL_VALIDATE_SCHEMA(config):
    if config[CONF_UART_DEBUG] and CONF_UART_ID not in config and CONF_UART_RX_PIN not in config:
        raise cv.Invalid("uart_debug requires uart_rx_pin or uart_id", [CONF_UART_DEBUG])
    if CONF_UART_ID in config:
        uart.final_validate_device_schema(
            "chilipad", baud_rate=115200, require_rx=True, data_bits=8, parity="NONE", stop_bits=1
        )(config)
    return config


async def to_code(config):
    esp32.include_builtin_idf_component("esp_driver_rmt")
    var = await climate.new_climate(config)
    await cg.register_component(var, config)
    if config[CONF_UART_DEBUG]:
        cg.add(var.set_uart_debug(True))
    if CONF_UART_RX_PIN in config:
        bus_id = config[CONF_DOCK_UART_COMPONENT_ID]
        await uart.to_code(
            {
                CONF_ID: bus_id,
                CONF_RX_PIN: config[CONF_UART_RX_PIN],
                CONF_BAUD_RATE: 115200,
                CONF_RX_BUFFER_SIZE: 4096,
                uart.CONF_DATA_BITS: 8,
                uart.CONF_PARITY: "NONE",
                uart.CONF_STOP_BITS: 1,
                uart.CONF_RX_TIMEOUT: 2,
            }
        )
        await uart.register_uart_device(var, {CONF_UART_ID: bus_id})
    elif CONF_UART_ID in config:
        await uart.register_uart_device(var, config)
    for option in PIN_OPTIONS:
        if option not in config:
            continue
        pin = await cg.gpio_pin_expression(config[option])
        cg.add(getattr(var, f"set_{option}")(pin))
