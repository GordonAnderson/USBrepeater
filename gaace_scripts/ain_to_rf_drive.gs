// ain_to_rf_drive.gs: the analog input (0 to 10 V) sets the RF generator's drive (0 to 100 %).
//
// Runs on the GAACE Gateway. Each run (one thread tick):
//   volts = AdcScaleM * counts + AdcScaleB     (this unit's own calibration, GADCM / GADCB)
//   drive = volts * 10, limited to 0..100      (0 V -> 0 %, 10 V -> 100 %)
//   SDRV,<drive> to the RF generator, only when the drive has moved by DEADBAND or more
//
// The RF generator is found with device("*"): whatever instrument is on the lowest-numbered
// connector, whatever its name. With more than one instrument connected, change "*" to the
// generator's name (e.g. "RFgen") or its connector ("#2").
//
// If the generator is unplugged or doesn't accept a value, the next run sends again, so the
// drive is put back as soon as it's reachable.
//
// The run rate is the slot's thread interval, e.g. 100 ms (10 updates a second):
//   STINT,Script1,100
//   STENA,Script1,TRUE
// SCRIPTSAVE,1 keeps the script and its interval across a power cycle.

var last: float;      // drive last sent, in %
var sent;             // 1 once the generator has accepted a value

rf = device("*");
if (ready(rf)) {
  m = cmdf("GADCM");                  // volts per count (unit's calibration)
  b = cmdf("GADCB");                  // volts at 0 counts
  volts = m * read_adc() + b;

  drive = volts * 10.0;
  if (drive < 0.0)   { drive = 0.0; }
  if (drive > 100.0) { drive = 100.0; }
  drive = (float)((int)(drive * 100.0 + 0.5)) / 100.0;   // 2 decimal places, like GDRV

  d = drive - last;
  if (d < 0.0) { d = -d; }
  if (sent == 0 || d >= 0.1) {        // DEADBAND = 0.1 %: input noise doesn't cause a send every run
    ok = dcmd(rf, "SDRV", drive);     // 1 = the generator acknowledged the setting
    if (ok == 1) {
      last = drive;
      sent = 1;
    } else {
      sent = 0;
    }
  }
} else {
  sent = 0;                           // not reachable: send again once it is
}
