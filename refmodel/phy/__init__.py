"""Reference models of the PHY (docs/design/phy_model.md), written from PCIe 6.0 Chapter 8.

  levels    bits <-> level numbers <-> symbol values, PRBS patterns
  tx        TX FFE (integer), presets of Tables 8-1 and 8-2, driver levels and RLM
  channel   loss model, driver edge, behavioral CTLE, pulse and step responses
  rx        ADC, FFE, DFE, slicer, sign-sign LMS (integer, one 32-symbol block per call)
  cdr       phase detectors, loop filter, phase code (integer)
  link      one Lane end to end: TX -> channel -> RX, noise, jitter, frequency offset
  analysis  error rate formulas, statistical eye, eye height, figure of merit
"""
