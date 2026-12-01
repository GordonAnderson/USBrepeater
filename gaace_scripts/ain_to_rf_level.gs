// ain_to_rf_level.gs: the analog input (0 to 10 V) sets the RF generator's level setpoint.
//
// Runs on the GAACE Gateway. Each run (one thread tick):
//   volts = AdcScaleM * counts + AdcScaleB       (this unit's own calibration, GADCM / GADCB)
//   level = volts / 10 * fullScale, limited to 0..fullScale
//   SRFV,<level> to the RF generator, only when the level has moved by 0.1 % of full scale or more
//
// SET fullScale BELOW to the level wanted at 10 V input, in the generator's SRFV units (GRFV
// reads it back). 0 V (or any negative input) gives 0.
//
// The setpoint only controls the output while the generator is in closed-loop (automatic)
// mode, SMODE,TRUE; in manual mode (SMODE,FALSE) the drive sets the output and the setpoint is
// just stored. This script doesn't change the mode: set it once on the generator.
//
// The RF generator is found with device("*"): whatever instrument is on the lowest-numbered
// connector, whatever its name. With more than one instrument connected, change "*" to the
// generator's name (e.g. "RFgen") or its connector ("#2").
//
// If the generator is unplugged or doesn't accept a value, the next run sends again, so the
// setpoint is put back as soon as it's reachable.
//
// The run rate is the slot's thread interval, e.g. 100 ms (10 updates a second):
//   STINT,Script2,100
//   STENA,Script2,TRUE
// SCRIPTSAVE,2 keeps the script and its interval across a power cycle.

var last: float;      // level last sent
var sent;             // 1 once the generator has accepted a value

fullScale = 500.0;    // level at 10 V input  <-- SET THIS

rf = device("*");
if (ready(rf)) {
  m = cmdf("GADCM");                  // volts per count (unit's calibration)
  b = cmdf("GADCB");                  // volts at 0 counts
  volts = m * read_adc() + b;

  level = volts / 10.0 * fullScale;
  if (level < 0.0)       { level = 0.0; }
  if (level > fullScale) { level = fullScale; }
  level = (float)((int)(level * 100.0 + 0.5)) / 100.0;   // 2 decimal places, like GRFV

  d = level - last;
  if (d < 0.0) { d = -d; }
  if (sent == 0 || d >= fullScale * 0.001) {   // deadband 0.1 % of full scale: noise doesn't send every run
    ok = dcmd(rf, "SRFV", level);     // 1 = the generator acknowledged the setting
    if (ok == 1) {
      last = level;
      sent = 1;
    } else {
      sent = 0;
    }
  }
} else {
  sent = 0;                           // not reachable: send again once it is
}
