package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

class ElevatorSoftLimitsTest {
  @Test
  void mapsBothMeasuredTurnDirectionsIntoUpwardTravel() {
    var limits = new ElevatorSoftLimits(-32.0400390625, 32.04248046875);
    var upper = limits.position(-59.83984375, 59.83642578125);

    assertEquals(27.799805, upper.id0UpRotations(), 1e-6);
    assertEquals(27.793945, upper.id11UpRotations(), 1e-6);
    assertTrue(upper.isValid());
  }

  @Test
  void referencesNewRotorOffsetsAndAllowsDepartureFromTheLowerPoint() {
    var limits = new ElevatorSoftLimits(-3.75, 1.25);
    var lower = limits.position(-3.75, 1.25);

    assertEquals(0.0, lower.id0UpRotations());
    assertEquals(0.0, lower.id11UpRotations());
    assertTrue(lower.remainingToLimit(true) > 0.0);
    assertTrue(lower.remainingToLimit(false) <= 0.0);

    var movingUp = limits.position(-4.5, 1.85);
    assertEquals(0.6, movingUp.progress(true), 1e-6);
    assertEquals(-0.75, movingUp.progress(false), 1e-6);
  }

  @Test
  void stopsAtUpperLimitWhenEitherMotorArrivesFirst() {
    double id0Upper = ElevatorSoftLimits.ID0_TRAVEL_ROTATIONS - ElevatorSoftLimits.END_MARGIN_ROTATIONS;
    double id11Upper = ElevatorSoftLimits.ID11_TRAVEL_ROTATIONS - ElevatorSoftLimits.END_MARGIN_ROTATIONS;
    var id0First = new ElevatorSoftLimits.Position(id0Upper + 0.1, id11Upper - 0.4);
    var id11First = new ElevatorSoftLimits.Position(id0Upper - 0.4, id11Upper + 0.1);

    for (var position : new ElevatorSoftLimits.Position[]{id0First, id11First}) {
      assertTrue(position.isValid());
      assertTrue(position.remainingToLimit(true) <= 0.0);
      assertTrue(position.remainingToLimit(false) > 0.0);
    }
  }

  @Test
  void stopsAtLowerLimitWhenEitherMotorArrivesFirst() {
    var id0First = new ElevatorSoftLimits.Position(0.95, 1.25);
    var id11First = new ElevatorSoftLimits.Position(1.25, 0.95);

    for (var position : new ElevatorSoftLimits.Position[]{id0First, id11First}) {
      assertTrue(position.isValid());
      assertTrue(position.remainingToLimit(false) <= 0.0);
      assertTrue(position.remainingToLimit(true) > 0.0);
    }
  }

  @Test
  void usesModeSpecificLowerMarginForEitherMotor() {
    double lowerMargin = 3.0;
    var above = new ElevatorSoftLimits.Position(3.1, 3.2);
    var id0First = new ElevatorSoftLimits.Position(3.0, 3.2);
    var id11First = new ElevatorSoftLimits.Position(3.2, 3.0);

    assertEquals(0.1, above.remainingToLimit(false, lowerMargin), 1e-6);
    assertEquals(0.0, id0First.remainingToLimit(false, lowerMargin), 1e-6);
    assertEquals(0.0, id11First.remainingToLimit(false, lowerMargin), 1e-6);
    assertEquals(2.0, id11First.remainingToLimit(false), 1e-6);
    assertEquals(id11First.remainingToLimit(true), id11First.remainingToLimit(true, lowerMargin), 1e-6);
  }

  @Test
  void rejectsDisagreementAndOutOfRangePosition() {
    assertFalse(new ElevatorSoftLimits.Position(3.0, 1.0).isValid());
    assertFalse(new ElevatorSoftLimits.Position(-2.0, -1.9).isValid());
    double outsideUpper = Math.max(ElevatorSoftLimits.ID0_TRAVEL_ROTATIONS,
        ElevatorSoftLimits.ID11_TRAVEL_ROTATIONS) + 2.0;
    assertFalse(new ElevatorSoftLimits.Position(outsideUpper, outsideUpper).isValid());
    assertFalse(new ElevatorSoftLimits.Position(Double.NaN, 0.0).isValid());
  }

  @Test
  void learnsFollowerApiSignAtStartAndKeepsItForTheTrip() {
    var limits = new ElevatorSoftLimits(26.129395, 26.121094);
    assertEquals(0.0, limits.followerUpwardRate(12.0), 1e-6);
    var movingUp = limits.position(25.429395, 25.421094);

    assertTrue(movingUp.isValid());
    assertEquals(0.7, movingUp.id11UpRotations(), 1e-6);
    assertEquals(-12.0, limits.followerUpwardRate(12.0), 1e-6);
    var upper = limits.position(-1.633789, -1.631836);
    assertEquals(27.752930, upper.id11UpRotations(), 1e-6);
    assertTrue(upper.isValid());

    var reversedFollower = limits.position(25.129395, 27.121094);
    assertFalse(reversedFollower.isValid());
  }

  @Test
  void allowsMoreClearanceWhenApproachingEitherLimitAtSpeed() {
    var nearUpper = new ElevatorSoftLimits.Position(ElevatorSoftLimits.ID0_TRAVEL_ROTATIONS - 2.1,
        ElevatorSoftLimits.ID11_TRAVEL_ROTATIONS - 2.2);
    var nearLower = new ElevatorSoftLimits.Position(2.0, 2.1);

    assertTrue(nearUpper.remainingToLimit(true) > 0.0);
    assertTrue(nearUpper.shouldStopBeforeLimit(true, 28.0));
    assertFalse(nearUpper.shouldStopBeforeLimit(true, 8.0));
    assertTrue(nearLower.remainingToLimit(false) > 0.0);
    assertTrue(nearLower.shouldStopBeforeLimit(false, 33.0));
    assertFalse(nearLower.shouldStopBeforeLimit(false, 8.0));
  }

  @Test
  void keepsStaticLimitForSlowApproachAndAllowsTravelAwayFromIt() {
    var upper = new ElevatorSoftLimits.Position(
        ElevatorSoftLimits.ID0_TRAVEL_ROTATIONS - ElevatorSoftLimits.END_MARGIN_ROTATIONS + 0.05,
        ElevatorSoftLimits.ID11_TRAVEL_ROTATIONS - ElevatorSoftLimits.END_MARGIN_ROTATIONS - 0.05);
    var lower = new ElevatorSoftLimits.Position(0.9, 1.1);

    assertTrue(upper.shouldStopBeforeLimit(true, 0.0));
    assertFalse(upper.shouldStopBeforeLimit(false, 33.0));
    assertTrue(lower.shouldStopBeforeLimit(false, 0.0));
    assertFalse(lower.shouldStopBeforeLimit(true, 28.0));
  }
}
