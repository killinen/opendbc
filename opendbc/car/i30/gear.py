# RPM per m/s and tolerance. Only gears 3 through 6 were characterized.
RATIOS = ((3, 173.4, 13.), (4, 130.6, 10.), (5, 105.7, 8.), (6, 92.1, 6.))


class Transmission:
  """Diagnostic estimates only. Idle RPM can mimic an engaged gear."""
  def __init__(self):
    self.clutch = False
    self.clutch_samples = 0
    self.gear = 0
    self.gear_samples = 0
    self.last_rpm_time = 0

  def update(self, speed, rpm, timestamp, valid):
    in_range = speed >= 2. and rpm >= 700.
    gear = 0
    if in_range:
      ratio = rpm / speed
      nearest, center, tolerance = min(RATIOS, key=lambda entry: abs(ratio - entry[1]))
      error = abs(ratio - center)
      aligned = error < tolerance * 0.8
      transition = aligned if self.clutch else error > tolerance * 2.
      self.clutch_samples = self.clutch_samples + 1 if transition else 0
      if self.clutch_samples >= (4 if self.clutch else 2):
        self.clutch = not self.clutch
        self.clutch_samples = 0
      if aligned and valid and not self.clutch and timestamp > 0:
        gear = nearest
    else:
      self.clutch_samples = 0  # hold clutch below the estimation range

    # Clutch counts control cycles, gear confirmation counts fresh RPM observations.
    if gear != self.gear or timestamp < self.last_rpm_time or not gear:
      self.gear = gear
      self.gear_samples = 0
      self.last_rpm_time = 0
    if gear and timestamp > self.last_rpm_time:
      self.gear_samples = min(4, self.gear_samples + 1)
      self.last_rpm_time = timestamp
    return self.gear if self.gear_samples == 4 else 0
