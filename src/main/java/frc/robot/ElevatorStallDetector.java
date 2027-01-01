package frc.robot;

/** Debounces dual-motor stall evidence within one powered direction. Only use fresh CAN data. */
final class ElevatorStallDetector {
  // Just over three 20 ms robot loops; a single low-speed sample must never trip the detector.
  static final double EVIDENCE_WINDOW_SECONDS = 0.065;
  static final double UP_RELEASE_SPEED_RPS = 8.0;
  private static final double SETTLED_CURRENT_RATIO = 0.50;

  record Sample(double id0Amps, double id11Amps, double id0Rps, double id11Rps,
                double id0CurrentTime, double id11CurrentTime, double id0SpeedTime, double id11SpeedTime) {
    private double maxSpeed() {
      return Math.max(Math.abs(id0Rps), Math.abs(id11Rps));
    }

    private boolean newerThan(Sample previous) {
      return previous == null || (id0CurrentTime > previous.id0CurrentTime
          && id11CurrentTime > previous.id11CurrentTime && id0SpeedTime > previous.id0SpeedTime
          && id11SpeedTime > previous.id11SpeedTime);
    }
  }

  private final double id0TripAmps;
  private final double id11TripAmps;
  private final double confirmSeconds;
  private Sample lastSample;
  private double candidateSince = Double.NaN;

  ElevatorStallDetector(double id0TripAmps, double id11TripAmps, double confirmSeconds) {
    this.id0TripAmps = id0TripAmps;
    this.id11TripAmps = id11TripAmps;
    this.confirmSeconds = confirmSeconds;
  }

  void reset(Sample beforeOutput) {
    lastSample = beforeOutput;
    candidateSince = Double.NaN;
  }

  boolean update(boolean upward, double now, Sample sample, double lowSpeedRps) {
    double speed = sample.maxSpeed();
    double releaseSpeed = upward ? Math.max(lowSpeedRps, UP_RELEASE_SPEED_RPS) : lowSpeedRps;
    boolean loaded = Math.abs(sample.id0Amps()) >= id0TripAmps
        && Math.abs(sample.id11Amps()) >= id11TripAmps;
    if (!loaded || speed > releaseSpeed || now - candidateSince > EVIDENCE_WINDOW_SECONDS) {
      candidateSince = Double.NaN;
    }
    if (!sample.newerThan(lastSample)) return false;
    lastSample = sample;
    // The upper hysteresis only preserves evidence. Both the first and confirming sample
    // still need both motors at or below the original low-speed threshold.
    if (!loaded || !(speed <= lowSpeedRps)) return false;
    if (!hasCandidate()) {
      candidateSince = now;
      return false;
    }
    return now - candidateSince >= confirmSeconds;
  }

  boolean hasCandidate() { return !Double.isNaN(candidateSince); }

  boolean settled(Sample sample, double lowSpeedRps) {
    return sample.maxSpeed() <= lowSpeedRps
        && Math.abs(sample.id0Amps()) < id0TripAmps * SETTLED_CURRENT_RATIO
        && Math.abs(sample.id11Amps()) < id11TripAmps * SETTLED_CURRENT_RATIO;
  }
}
