import esphome.codegen as cg
from esphome.components import cover, sensor, text_sensor, uart
from esphome.components.const import CONF_WINDOW
import esphome.config_validation as cv
from esphome.const import (
    CONF_ID,
    CONF_OUTDOOR_TEMPERATURE,
    CONF_WIND_SPEED,
    DEVICE_CLASS_AWNING,
    DEVICE_CLASS_BLIND,
    DEVICE_CLASS_HUMIDITY,
    DEVICE_CLASS_ILLUMINANCE,
    DEVICE_CLASS_TEMPERATURE,
    DEVICE_CLASS_WIND_SPEED,
    DEVICE_CLASS_WINDOW,
    ENTITY_CATEGORY_DIAGNOSTIC,
    STATE_CLASS_MEASUREMENT,
    UNIT_CELSIUS,
    UNIT_LUX,
    UNIT_METER_PER_SECOND,
    UNIT_PERCENT,
)

DOMAIN = "wisotronic"
DEPENDENCIES = ["uart"]
CODEOWNERS = ["@torfbolt"]
AUTO_LOAD = ["sensor", "cover", "text_sensor"]
MULTI_CONF = True

CONF_DEVICE_TIME = "device_time"
CONF_AWNING = "awning"
CONF_BLIND1 = "blind1"
CONF_BLIND2 = "blind2"
CONF_CONTROL_UNIT_TEMPERATURE = "control_unit_temperature"
CONF_INDOOR_TEMPERATURE = "indoor_temperature"
CONF_INDOOR_HUMIDITY = "indoor_humidity"
CONF_RAIN = "rain"
CONF_PHOTO1_BRIGHTNESS = "photo1_brightness"
CONF_PHOTO2_BRIGHTNESS = "photo2_brightness"
CONF_PHOTO3_BRIGHTNESS = "photo3_brightness"
CONF_TWILIGHT_BRIGHTNESS = "twilight_brightness"

wisotronic_ns = cg.esphome_ns.namespace("wisotronic")
WisotronicCustomComponent = wisotronic_ns.class_(
    "WisotronicCustomComponent", cg.Component, uart.UARTDevice
)
WisotronicCover = wisotronic_ns.class_("WisotronicCover", cover.Cover)

COVERS = [
    (CONF_AWNING, 0, "set_awning_cover"),
    (CONF_WINDOW, 1, "set_window_cover"),
    (CONF_BLIND1, 2, "set_blind1_cover"),
    (CONF_BLIND2, 3, "set_blind2_cover"),
]

SENSORS = [
    (CONF_CONTROL_UNIT_TEMPERATURE, "set_control_unit_temperature_sensor"),
    (CONF_OUTDOOR_TEMPERATURE, "set_outdoor_temperature_sensor"),
    (CONF_INDOOR_TEMPERATURE, "set_indoor_temperature_sensor"),
    (CONF_INDOOR_HUMIDITY, "set_indoor_humidity_sensor"),
    (CONF_WIND_SPEED, "set_wind_speed_sensor"),
    (CONF_RAIN, "set_rain_sensor"),
    (CONF_PHOTO1_BRIGHTNESS, "set_photo1_brightness_sensor"),
    (CONF_PHOTO2_BRIGHTNESS, "set_photo2_brightness_sensor"),
    (CONF_PHOTO3_BRIGHTNESS, "set_photo3_brightness_sensor"),
    (CONF_TWILIGHT_BRIGHTNESS, "set_twilight_brightness_sensor"),
]

CONFIG_SCHEMA = cv.Schema(
    {
        cv.GenerateID(): cv.declare_id(WisotronicCustomComponent),
        cv.Optional(CONF_DEVICE_TIME): text_sensor.text_sensor_schema(
            entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
        ),
        cv.Optional(CONF_AWNING): cover.cover_schema(
            WisotronicCover, device_class=DEVICE_CLASS_AWNING
        ),
        cv.Optional(CONF_WINDOW): cover.cover_schema(
            WisotronicCover, device_class=DEVICE_CLASS_WINDOW
        ),
        cv.Optional(CONF_BLIND1): cover.cover_schema(
            WisotronicCover, device_class=DEVICE_CLASS_BLIND
        ),
        cv.Optional(CONF_BLIND2): cover.cover_schema(
            WisotronicCover, device_class=DEVICE_CLASS_BLIND
        ),
        cv.Optional(CONF_CONTROL_UNIT_TEMPERATURE): sensor.sensor_schema(
            unit_of_measurement=UNIT_CELSIUS,
            accuracy_decimals=1,
            device_class=DEVICE_CLASS_TEMPERATURE,
            state_class=STATE_CLASS_MEASUREMENT,
        ),
        cv.Optional(CONF_OUTDOOR_TEMPERATURE): sensor.sensor_schema(
            unit_of_measurement=UNIT_CELSIUS,
            accuracy_decimals=1,
            device_class=DEVICE_CLASS_TEMPERATURE,
            state_class=STATE_CLASS_MEASUREMENT,
        ),
        cv.Optional(CONF_INDOOR_TEMPERATURE): sensor.sensor_schema(
            unit_of_measurement=UNIT_CELSIUS,
            accuracy_decimals=1,
            device_class=DEVICE_CLASS_TEMPERATURE,
            state_class=STATE_CLASS_MEASUREMENT,
        ),
        cv.Optional(CONF_INDOOR_HUMIDITY): sensor.sensor_schema(
            unit_of_measurement=UNIT_PERCENT,
            accuracy_decimals=1,
            device_class=DEVICE_CLASS_HUMIDITY,
            state_class=STATE_CLASS_MEASUREMENT,
        ),
        cv.Optional(CONF_WIND_SPEED): sensor.sensor_schema(
            unit_of_measurement=UNIT_METER_PER_SECOND,
            accuracy_decimals=1,
            device_class=DEVICE_CLASS_WIND_SPEED,
            state_class=STATE_CLASS_MEASUREMENT,
        ),
        cv.Optional(CONF_RAIN): sensor.sensor_schema(
            accuracy_decimals=0,
        ),
        cv.Optional(CONF_PHOTO1_BRIGHTNESS): sensor.sensor_schema(
            unit_of_measurement=UNIT_LUX,
            accuracy_decimals=0,
            device_class=DEVICE_CLASS_ILLUMINANCE,
            state_class=STATE_CLASS_MEASUREMENT,
        ),
        cv.Optional(CONF_PHOTO2_BRIGHTNESS): sensor.sensor_schema(
            unit_of_measurement=UNIT_LUX,
            accuracy_decimals=0,
            device_class=DEVICE_CLASS_ILLUMINANCE,
            state_class=STATE_CLASS_MEASUREMENT,
        ),
        cv.Optional(CONF_PHOTO3_BRIGHTNESS): sensor.sensor_schema(
            unit_of_measurement=UNIT_LUX,
            accuracy_decimals=0,
            device_class=DEVICE_CLASS_ILLUMINANCE,
            state_class=STATE_CLASS_MEASUREMENT,
        ),
        cv.Optional(CONF_TWILIGHT_BRIGHTNESS): sensor.sensor_schema(
            unit_of_measurement=UNIT_LUX,
            accuracy_decimals=1,
            device_class=DEVICE_CLASS_ILLUMINANCE,
            state_class=STATE_CLASS_MEASUREMENT,
        ),
    }
).extend(uart.UART_DEVICE_SCHEMA)


async def to_code(config):
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)
    await uart.register_uart_device(var, config)

    if device_time_config := config.get(CONF_DEVICE_TIME):
        sens = await text_sensor.new_text_sensor(device_time_config)
        cg.add(var.set_device_time(sens))

    for key, tag, setter in COVERS:
        if cover_config := config.get(key):
            cov = await cover.new_cover(cover_config)
            cg.add(getattr(var, setter)(cov))
            cg.add(cov.set_parent(var))
            cg.add(cov.set_cover_tag(tag))

    sensors = sensor.sub_sensors(config)
    for key, setter in SENSORS:
        await sensors(key, getattr(var, setter))
