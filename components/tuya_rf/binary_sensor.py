from esphome.components import binary_sensor, remote_base

# The binary sensors of remote_receiver, for the codes of this receiver: they work
# with any remote_base receiver, but that platform wants a remote_receiver configured.
DEPENDENCIES = ["tuya_rf"]

CONFIG_SCHEMA = remote_base.validate_binary_sensor


async def to_code(config):
    var = await remote_base.build_binary_sensor(config)
    await binary_sensor.register_binary_sensor(var, config)
