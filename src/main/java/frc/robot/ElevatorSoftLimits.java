package frc.robot;

/** Calibrated rotor travel from the marked lower point on the new elevator. */
final class ElevatorSoftLimits {
  static final double ID0_TRAVEL_ROTATIONS = 28.3;//27.799805;电机圈数
  static final double ID11_TRAVEL_ROTATIONS = 28.2;//27.793945;电机圈数
  static final double END_MARGIN_ROTATIONS = 1.0;
  private static final double POSITION_TOLERANCE_ROTATIONS = 1.5;
  private static final double SIGN_CONFIRM_TRAVEL_ROTATIONS = 0.5;
  // Logged upward coasting was up to 61 ms of travel at the trigger speed. Include loop delay.
  private static final double NEUTRAL_TRAVEL_SECONDS = 0.08;
  private final double id0LowerRotations;
  private final double id11LowerRotations;
  private double id11UpSign;

  ElevatorSoftLimits(double id0LowerRotations, double id11LowerRotations) {
    this.id0LowerRotations = id0LowerRotations;
    this.id11LowerRotations = id11LowerRotations;
  }

  Position position(double id0RotorRotations, double id11RotorRotations) {
    double id0Up = id0LowerRotations - id0RotorRotations;
    double id11Delta = id11RotorRotations - id11LowerRotations;
    double id11Magnitude = Math.abs(id11Delta);
    // Phoenix can report the follower's rotor position in the opposite sign to Tuner self-test.
    // Lock the sign after both rotors have moved together upward from the lower reference.
    if (id11UpSign == 0.0 && id0Up >= SIGN_CONFIRM_TRAVEL_ROTATIONS
        && id11Magnitude >= SIGN_CONFIRM_TRAVEL_ROTATIONS
        && Math.abs(id0Up - id11Magnitude) <= POSITION_TOLERANCE_ROTATIONS) {
      id11UpSign = Math.copySign(1.0, id11Delta);
    }
    return new Position(id0Up, id11UpSign == 0.0 ? id11Magnitude : id11UpSign * id11Delta);
  }

  double followerUpwardRate(double referenceRotorRate) {
    return id11UpSign * referenceRotorRate;
  }

  record Position(double id0UpRotations, double id11UpRotations) {
    boolean isValid() {
      return Math.abs(id0UpRotations - id11UpRotations) <= POSITION_TOLERANCE_ROTATIONS
          && Math.min(id0UpRotations, id11UpRotations) >= -POSITION_TOLERANCE_ROTATIONS
          && id0UpRotations <= ID0_TRAVEL_ROTATIONS + POSITION_TOLERANCE_ROTATIONS
          && id11UpRotations <= ID11_TRAVEL_ROTATIONS + POSITION_TOLERANCE_ROTATIONS;
    }

    double remainingToLimit(boolean upward) {
      return remainingToLimit(upward, END_MARGIN_ROTATIONS);
    }

    double remainingToLimit(boolean upward, double lowerMarginRotations) {
      if (!upward) {
        return Math.min(id0UpRotations, id11UpRotations) - lowerMarginRotations;
      }
      double id0Remaining = ID0_TRAVEL_ROTATIONS - id0UpRotations;
      double id11Remaining = ID11_TRAVEL_ROTATIONS - id11UpRotations;
      return Math.min(id0Remaining, id11Remaining) - END_MARGIN_ROTATIONS;
    }

    boolean shouldStopBeforeLimit(boolean upward, double maxRotorSpeedRps) {
      //double extraClearance = Math.max(0.0,
          //maxRotorSpeedRps * NEUTRAL_TRAVEL_SECONDS - END_MARGIN_ROTATIONS);
          double neutralTravelSeconds = upward ? 0.08 : NEUTRAL_TRAVEL_SECONDS;
          double extraClearance = Math.max(0.0,
    maxRotorSpeedRps * neutralTravelSeconds - END_MARGIN_ROTATIONS);
      return remainingToLimit(upward) <= extraClearance;
    }

    double progress(boolean upward) {
      return upward ? Math.min(id0UpRotations, id11UpRotations)
          : -Math.max(id0UpRotations, id11UpRotations);
    }
  }
}
