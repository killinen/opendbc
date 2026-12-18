from opendbc.car.i30.values import CAR

# Observed GD bus 0 signature. Include the uncommon short frames. Extra diagnostic
# responses vary during startup. The ordinary single-bus subset matcher is insufficient.
GD = dict.fromkeys((0x080, 0x081, 0x0a0, 0x0a1, 0x130, 0x131, 0x140, 0x153, 0x164, 0x165, 0x18f, 0x1f1, 0x220,
                    0x260, 0x2a0, 0x2c0, 0x316, 0x329, 0x350, 0x4b1, 0x4f0, 0x4f1, 0x545, 0x5a0, 0x690), 8)
GD.update({0x2b0: 5, 0x5a2: 4, 0x5e4: 3})
TRQI_ID = 0x639
TRQI_PREFIX = b"\x01" + (0x54525101).to_bytes(4, "little")  # protocol version, product ID


def match_i30(finger, identities):
  # Identity arrives before the live ADC/IO streams. Require their health in
  # CarState independently. This match can only select a passive interface.
  if not GD.items() <= finger[0].items() or finger[1].get(0x201) != 6 or len(identities) != 1:
    return None
  identity = next(iter(identities))
  if len(identity) == 8 and identity.startswith(TRQI_PREFIX):
    return CAR.HYUNDAI_I30_GD_2014
  return None
