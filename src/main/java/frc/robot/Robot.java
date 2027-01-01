package frc.robot;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.Rotations;
import static edu.wpi.first.units.Units.RotationsPerSecond;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.ClosedLoopGeneralConfigs;
import com.ctre.phoenix6.configs.FeedbackConfigs;
import com.ctre.phoenix6.configs.MotionMagicConfigs;
import com.ctre.phoenix6.configs.Slot1Configs;
import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.AppliedRotorPolarityValue;
import com.ctre.phoenix6.signals.ControlModeValue;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.DataLogManager;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

/** Manual drive and calibrated position-based elevator reciprocation. */
public class Robot extends TimedRobot {
  private static final int LEADER_CAN_ID = 0;
  private static final int FOLLOWER_CAN_ID = 11;
  private static final MotorAlignmentValue FOLLOWER_ALIGNMENT = MotorAlignmentValue.Opposed;
  private static final double UP_OUTPUT_SIGN = -1.0;
  private static final double SPEED = 0.40;
  private static final double MAX_SIGNAL_AGE_SECONDS = 0.10;
  private static final double POSITION_REFERENCE_TIMEOUT_SECONDS = 0.20;

  // Keep the on-robot tuning. The detector also requires a second, new CAN sample set.
  private static final double STALL_ID0_CURRENT_AMPS = 30.0;
  private static final double STALL_ID11_CURRENT_AMPS = 40.0;
  private static final double STALL_MAX_SPEED_RPS = 21.0;
  private static final double STALL_CONFIRM_SECONDS = 0.02;
  private static final double AUTO_REVERSE_DWELL_SECONDS = 0.10;
  private static final double AUTO_REVERSE_SETTLE_TIMEOUT_SECONDS = 0.20;
  private static final double AUTO_STALL_MAX_SPEED_RPS = 5.0;
  private static final double AUTO_DESCENT_HANDOFF_MAX_RPS = 15.0;
  private static final double LOWER_REFERENCE_MAX_SPEED_RPS = 0.5;
  // Leave room for the elevator to coast after the automatic descent.
  private static final double AUTO_LOWER_MARGIN_ROTATIONS = 3.0;
  private static final double AUTO_SLOWDOWN_ROTATIONS = 5.0;
  private static final double AUTO_NEAR_LIMIT_DUTY = 0.35;
  private static final double AUTO_MIN_PROGRESS_ROTATIONS = 0.50;
  private static final double AUTO_NO_PROGRESS_SECONDS = 0.40;
  private static final int TOP_HOLD_SLOT = 1;
  private static final double TOP_HOLD_EXTRA_MARGIN_ROTATIONS = 0.3;
  private static final double TOP_HOLD_UP_ROTATIONS = Math.min(
      ElevatorSoftLimits.ID0_TRAVEL_ROTATIONS, ElevatorSoftLimits.ID11_TRAVEL_ROTATIONS)
      - ElevatorSoftLimits.END_MARGIN_ROTATIONS - Math.max(0.0, TOP_HOLD_EXTRA_MARGIN_ROTATIONS);
  private static final double TOP_HOLD_CRUISE_RPS = 10.0;
  private static final double TOP_HOLD_ACCEL_RPS2 = 25.0;
  // Initial gains in rotor units. Tune for the actual elevator under load.
  private static final double TOP_HOLD_KP = 1.5;
  private static final double TOP_HOLD_KD = 0.06;
  private static final double TOP_HOLD_KV = 0.11;
  private static final double TOP_HOLD_KG_VOLTS = -1.0;
  private static final double TOP_HOLD_GRAVITY_TAPER_ROTATIONS = 1.0;
  private static final double TOP_HOLD_TOLERANCE_ROTATIONS = 0.75;
  private static final double TOP_HOLD_FEEDBACK_TOLERANCE_ROTATIONS = 1.0;
  private static final double TOP_HOLD_NO_PROGRESS_SECONDS = 0.75;
  private static final double TOP_HOLD_FOLLOWER_READY_SECONDS = 0.06;
  private static final double TOP_HOLD_FOLLOWER_TIMEOUT_SECONDS = 0.20;
  private static final String MODE = "Y/A manual, X position auto, RB raise and hold. Start sets lower reference";

  private enum Direction {
    UP,
    DOWN;

    Direction opposite() {
      return this == UP ? DOWN : UP;
    }

    String label() {
      return this == UP ? "up" : "down";
    }
  }

  private enum AutoExit {
    NONE,
    NORMAL,
    FAULT
  }

  private final XboxController controller = new XboxController(0);
  private final TalonFX leader = new TalonFX(LEADER_CAN_ID);
  private final TalonFX follower = new TalonFX(FOLLOWER_CAN_ID);
  private final StatusSignal<Voltage> leaderVoltage = leader.getSupplyVoltage();
  private final StatusSignal<Voltage> followerVoltage = follower.getSupplyVoltage();
  private final StatusSignal<Current> leaderCurrent = leader.getStatorCurrent(false);
  private final StatusSignal<Current> followerCurrent = follower.getStatorCurrent(false);
  private final StatusSignal<AngularVelocity> leaderSpeed = leader.getRotorVelocity(false);
  private final StatusSignal<AngularVelocity> followerSpeed = follower.getRotorVelocity(false);
  private final StatusSignal<Angle> leaderPosition = leader.getRotorPosition(false);
  private final StatusSignal<Angle> followerPosition = follower.getRotorPosition(false);
  private final StatusSignal<AppliedRotorPolarityValue> followerPolarity = follower.getAppliedRotorPolarity(false);
  private final StatusSignal<ControlModeValue> followerMode = follower.getControlMode(false);
  private final StatusSignal<Angle> topHoldFeedback = leader.getPosition(false);
  private final StatusSignal<Voltage> leaderMotorVoltage = leader.getMotorVoltage(false);
  // Send one-shot requests each loop so that the drive does not rely on persistent requests.
  private final DutyCycleOut drive = new DutyCycleOut(0).withEnableFOC(false).withUpdateFreqHz(0);
  private final Follower follow = new Follower(LEADER_CAN_ID, FOLLOWER_ALIGNMENT).withUpdateFreqHz(0);
  private final NeutralOut neutral = new NeutralOut().withUpdateFreqHz(0);
  private final MotionMagicVoltage topHold = new MotionMagicVoltage(0).withSlot(TOP_HOLD_SLOT)
      .withEnableFOC(false).withUpdateFreqHz(0);
  private final ElevatorStallDetector stall = new ElevatorStallDetector(
      STALL_ID0_CURRENT_AMPS, STALL_ID11_CURRENT_AMPS, STALL_CONFIRM_SECONDS);
  private StatusCode signalSetup = StatusCode.OK;
  private StatusCode positionSetup = StatusCode.OK;
  private String topHoldSetupError;
  private double topHoldRotorToMechanismRatio;
  private double topHoldTarget = Double.NaN;
  private double topHoldFollowerStart = Double.NaN;
  private double topHoldFollowerReady = Double.NaN;
  private ElevatorSoftLimits softLimits;
  private AppliedRotorPolarityValue followerReferencePolarity;
  private double positionProblemSince = Double.NaN;
  private boolean readyForPress;
  private boolean automaticRunning;
  private boolean topHoldActive;
  private boolean previousX;
  private boolean previousRb;
  private boolean previousStart;
  private Direction automaticDirection = Direction.UP;
  private Direction blockedDirection;
  private Direction drivenDirection;
  private double reverseNeutralSince = Double.NaN;
  private double autoProgress = Double.NaN;
  private double autoProgressTime;

  @Override
  public void robotInit() {
    SmartDashboard.putString("Elevator/Mode", MODE);
    SmartDashboard.putString("Elevator/Last auto exit", "None since boot");
    SmartDashboard.putString("Elevator/Last auto fault", "None since boot");
    SmartDashboard.putString("Elevator/Last auto fault CAN", "No snapshot since boot");
    leader.setExpiration(0.1);
    follower.setExpiration(0.1);
    leader.setSafetyEnabled(true);
    follower.setSafetyEnabled(true);
    // Phoenix Follower needs the leader's DutyCycle signal to update at >= 20 Hz.
    signalSetup = BaseStatusSignal.setUpdateFrequencyForAll(50,
        leader.getDutyCycle(), leaderVoltage, followerVoltage);
    StatusCode telemetrySetup = BaseStatusSignal.setUpdateFrequencyForAll(50,
        leaderCurrent, followerCurrent, leaderSpeed, followerSpeed);
    positionSetup = BaseStatusSignal.setUpdateFrequencyForAll(50,
        leaderPosition, followerPosition, followerPolarity);
    topHoldSetupError = configureTopHold();
    SmartDashboard.putString("Elevator/RB setup", topHoldSetupError == null ? "OK" : topHoldSetupError);
    SmartDashboard.putString("Elevator/Position signal setup", positionSetup.toString());
    SmartDashboard.putString("Elevator/Telemetry setup", telemetrySetup.toString());
    SmartDashboard.putNumber("Elevator/Stall ID0 current threshold A", STALL_ID0_CURRENT_AMPS);
    SmartDashboard.putNumber("Elevator/Stall ID11 current threshold A", STALL_ID11_CURRENT_AMPS);
    SmartDashboard.putNumber("Elevator/Stall max speed RPS", STALL_MAX_SPEED_RPS);
    SmartDashboard.putNumber("Elevator/Auto stall max speed RPS", AUTO_STALL_MAX_SPEED_RPS);
    SmartDashboard.putNumber("Elevator/Stall confirm seconds", STALL_CONFIRM_SECONDS);
    SmartDashboard.putNumber("Elevator/Stall up release speed RPS", ElevatorStallDetector.UP_RELEASE_SPEED_RPS);
    SmartDashboard.putNumber("Elevator/Stall evidence window seconds", ElevatorStallDetector.EVIDENCE_WINDOW_SECONDS);
    SmartDashboard.putNumber("Elevator/Auto reverse dwell seconds", AUTO_REVERSE_DWELL_SECONDS);
    DataLogManager.logNetworkTables(true);
    DataLogManager.start();
  }

  @Override
  public void disabledInit() {
    automaticDirection = Direction.UP;
    blockedDirection = null;
    previousX = false;
    inhibit("Not Teleop Enabled", AutoExit.NORMAL);
  }

  @Override
  public void robotPeriodic() {
    BaseStatusSignal.refreshAll(leaderVoltage, followerVoltage,
        leaderCurrent, followerCurrent, leaderSpeed, followerSpeed,
        leaderPosition, followerPosition, followerPolarity);
    if (topHoldSetupError == null) {
      BaseStatusSignal.refreshAll(topHoldFeedback, leaderMotorVoltage, followerMode);
    }
    boolean reset = leader.hasResetOccurred() | follower.hasResetOccurred();
    boolean positionFresh = positionSetup.isOK()
        && isFresh(leaderPosition) && isFresh(followerPosition) && isFresh(followerPolarity);
    double now = Timer.getFPGATimestamp();
    boolean positionUnavailable = softLimits != null && !positionFresh;
    ElevatorSoftLimits.Position position = softLimits != null && positionFresh && !reset
        ? relativePosition() : null;
    // During RB preparation the leader is neutral while follower polarity and position catch up.
    boolean waitingForRbFollower = topHoldActive && drivenDirection == null;
    boolean positionFault = position != null && !position.isValid() && !waitingForRbFollower;
    boolean positionProblem = positionUnavailable || positionFault;
    if (positionProblem && Double.isNaN(positionProblemSince)) positionProblemSince = now;
    boolean positionReferenceExpired = now - positionProblemSince >= POSITION_REFERENCE_TIMEOUT_SECONDS;
    if (reset || positionReferenceExpired) {
      softLimits = null;
      topHoldTarget = Double.NaN;
      position = null;
    }
    if (!positionProblem || reset || positionReferenceExpired) positionProblemSince = Double.NaN;

    boolean connected = controller.isConnected();
    boolean up = connected && controller.getYButton();
    boolean down = connected && controller.getAButton();
    boolean x = connected && controller.getXButton();
    boolean b = connected && controller.getBButton();
    boolean rb = connected && controller.getRightBumperButton();
    boolean start = connected && controller.getStartButton();
    boolean xPressed = x && !previousX;
    boolean rbPressed = rb && !previousRb;
    boolean startPressed = start && !previousStart;
    previousX = x;
    previousRb = rb;
    previousStart = start;

    String status;
    if (!signalSetup.isOK()) {
      status = inhibit("Talon FX CAN signal setup failed: " + signalSetup);
    } else if (reset) {
      status = inhibit("Talon FX reset. Set lower reference again");
    } else if (!hasFreshSupply(leaderVoltage)) {
      status = inhibit("ID 0 CAN feedback unavailable or stale");
    } else if (!hasFreshSupply(followerVoltage)) {
      status = inhibit("ID 11 CAN feedback unavailable or stale");
    } else if (!hasFreshMotorTelemetry()) {
      status = inhibit("Current/speed telemetry unavailable or stale");
    } else if (b && DriverStation.isTeleopEnabled()) {
      status = inhibit("Stopped by B", AutoExit.NORMAL);
    } else if (startPressed && !b && !DriverStation.isEStopped()
        && (DriverStation.isDisabled() || DriverStation.isTeleopEnabled())) {
      if (up || down || x || rb) {
        status = inhibit("Release Y/A/X/RB before setting lower reference", AutoExit.NORMAL);
      } else {
        status = referenceLowerPosition(positionFresh);
      }
    } else if (positionReferenceExpired) {
      status = inhibit("Rotor position feedback could not be verified. Set lower reference again");
    } else if (positionFault) {
      status = inhibit("Rotor positions disagree or are outside calibrated travel. Inspect drive");
    } else if (positionUnavailable) {
      boolean waitingToReverse = automaticRunning && !Double.isNaN(reverseNeutralSince)
          && now - reverseNeutralSince < AUTO_REVERSE_SETTLE_TIMEOUT_SECONDS
          && DriverStation.isTeleopEnabled() && connected && !rbPressed && !up && !down;
      status = waitingToReverse ? stopMotors("Waiting for fresh rotor position before reversing")
          : inhibit("Rotor position feedback unavailable or stale");
    } else if (!DriverStation.isTeleopEnabled()) {
      status = inhibit("Not Teleop Enabled", AutoExit.NORMAL);
    } else if (!connected) {
      status = inhibit("Xbox controller disconnected (port 0)");
    } else if (!readyForPress) {
      readyForPress = !up && !down && !x && !rb && !start;
      status = stopMotors(readyForPress ? readyStatus() : "Release Y/A/X/B/RB/Start before moving");
    } else if (up && down) {
      status = stopMotors("Y and A both held", AutoExit.NORMAL);
    } else if (up || down) {
      cancelAutomatic("Manual Y/A override", AutoExit.NORMAL);
      cancelTopHold();
      status = commandManual(up ? Direction.UP : Direction.DOWN, position, motorSample(),
          Timer.getFPGATimestamp());
    } else if (xPressed || (automaticRunning && !rbPressed)) {
      if (!positionFresh) {
        status = inhibit("Rotor position feedback unavailable or stale");
      } else if (position == null) {
        status = inhibit("Set lower reference with Start at the marked lower point");
      } else if (!position.isValid()) {
        status = inhibit("Rotor positions disagree or are outside calibrated travel. Inspect drive");
      } else {
        cancelTopHold();
        if (!automaticRunning) {
          automaticRunning = true;
          automaticDirection = Direction.UP;
          drivenDirection = null;
        }
        status = updateAutomatic(motorSample(), position, Timer.getFPGATimestamp());
      }
    } else if (rbPressed || topHoldActive) {
      if (!topHoldActive) {
        cancelAutomatic("RB selected", AutoExit.NORMAL);
        topHoldActive = true;
        drivenDirection = null;
      }
      status = updateTopHold(position, motorSample(), Timer.getFPGATimestamp());
    } else {
      status = stopMotors(readyStatus());
    }

    SmartDashboard.putBoolean("Elevator/AutomaticRunning", automaticRunning);
    SmartDashboard.putBoolean("Elevator/RB active", topHoldActive);
    SmartDashboard.putString("Elevator/AutomaticDirection", automaticDirection.name());
    SmartDashboard.putBoolean("Elevator/Auto reverse pending", !Double.isNaN(reverseNeutralSince));
    SmartDashboard.putString("Elevator/BlockedDirection",
        blockedDirection == null ? "NONE" : blockedDirection.name());
    SmartDashboard.putBoolean("Elevator/ReadyForPress", readyForPress);
    SmartDashboard.putBoolean("Elevator/Controller connected", connected);
    SmartDashboard.putString("Elevator/Buttons", (up ? "Y " : "") + (down ? "A " : "")
        + (x ? "X " : "") + (rb ? "RB " : "") + (start ? "Start " : "") + (b ? "B" : ""));
    SmartDashboard.putString("Elevator/Status", status);
    publishMotorTelemetry(positionFresh);
  }

  private String configureTopHold() {
    var configurator = leader.getConfigurator();
    var feedback = new FeedbackConfigs();
    StatusCode result = configurator.refresh(feedback, 0.10);
    if (!result.isOK()) return "Feedback config read failed " + result;
    if (feedback.FeedbackSensorSource != FeedbackSensorSourceValue.RotorSensor
        || !Double.isFinite(feedback.SensorToMechanismRatio) || feedback.SensorToMechanismRatio <= 0.0) {
      return "RB requires the internal rotor sensor and a positive mechanism ratio";
    }
    var closedLoop = new ClosedLoopGeneralConfigs();
    result = configurator.refresh(closedLoop, 0.10);
    if (!result.isOK()) return "Closed-loop config read failed " + result;
    if (closedLoop.ContinuousWrap) return "RB requires continuous wrap disabled";

    double ratio = feedback.SensorToMechanismRatio;
    result = configurator.apply(new Slot1Configs().withKP(TOP_HOLD_KP * ratio)
        .withKD(TOP_HOLD_KD * ratio).withKV(TOP_HOLD_KV * ratio)
        .withKG(0.0), 0.10);
    if (!result.isOK()) return "RB gain setup failed " + result;
    result = configurator.apply(new MotionMagicConfigs()
        .withMotionMagicCruiseVelocity(TOP_HOLD_CRUISE_RPS / ratio)
        .withMotionMagicAcceleration(TOP_HOLD_ACCEL_RPS2 / ratio), 0.10);
    if (!result.isOK()) return "RB motion profile setup failed " + result;
    // The follower tracks MotorVoltage in voltage mode and DutyCycle for manual and X.
    result = BaseStatusSignal.setUpdateFrequencyForAll(50, topHoldFeedback, leaderMotorVoltage, followerMode);
    if (!result.isOK()) return "RB signal setup failed " + result;
    topHoldRotorToMechanismRatio = ratio;
    return null;
  }

  private String referenceLowerPosition(boolean positionFresh) {
    if (!positionFresh) return inhibit("Waiting for fresh rotor positions", AutoExit.NORMAL);
    if (automaticRunning || topHoldActive || drivenDirection != null
        || !stall.settled(motorSample(), LOWER_REFERENCE_MAX_SPEED_RPS)) {
      return inhibit("Elevator must be stopped to set lower reference", AutoExit.NORMAL);
    }
    softLimits = new ElevatorSoftLimits(leaderPosition.getValue().in(Rotations),
        followerPosition.getValue().in(Rotations));
    followerReferencePolarity = followerPolarity.getValue();
    positionProblemSince = Double.NaN;
    topHoldTarget = topHoldSetupError == null && isFresh(topHoldFeedback)
        ? topHoldFeedback.getValue().in(Rotations) - TOP_HOLD_UP_ROTATIONS / topHoldRotorToMechanismRatio
        : Double.NaN;
    blockedDirection = null;
    automaticDirection = Direction.UP;
    return inhibit("Lower reference set", AutoExit.NORMAL);
  }

  private ElevatorSoftLimits.Position relativePosition() {
    double id11Rotations = followerInReferencePolarity(followerPosition.getValue().in(Rotations));
    return softLimits.position(leaderPosition.getValue().in(Rotations), id11Rotations);
  }

  private double followerInReferencePolarity(double value) {
    // Opposed follower control can change applied polarity relative to the disabled reference.
    return followerPolarity.getValue() == followerReferencePolarity ? value : -value;
  }

  private String updateTopHold(ElevatorSoftLimits.Position position,
                               ElevatorStallDetector.Sample sample, double now) {
    if (topHoldSetupError != null) return inhibit("RB unavailable. " + topHoldSetupError);
    if (position == null || !Double.isFinite(topHoldTarget)) {
      return inhibit("Set lower reference with Start at the marked lower point");
    }
    if (!isFresh(topHoldFeedback) || !isFresh(leaderMotorVoltage)) {
      return inhibit("RB closed-loop feedback unavailable or stale");
    }
    if (RobotController.isBrownedOut()) return inhibit("RB stopped on brownout");
    if (blockedDirection != null) return inhibit("Stall detected. Inspect before starting RB");
    if (drivenDirection == null) {
      String waiting = prepareTopHoldFollower(position, now);
      if (waiting != null) return waiting;
      stall.reset(sample);
    }
    if (!position.isValid()) return inhibit("Rotor positions disagree or are outside calibrated travel. Inspect drive");
    if (!isTopHoldFollowerActive()) return inhibit("ID 11 left follower mode during RB");

    double rotorError = TOP_HOLD_UP_ROTATIONS - position.id0UpRotations();
    double feedbackError = (topHoldFeedback.getValue().in(Rotations) - topHoldTarget)
        * topHoldRotorToMechanismRatio;
    if (Math.abs(feedbackError - rotorError) > TOP_HOLD_FEEDBACK_TOLERANCE_ROTATIONS) {
      return inhibit("RB closed-loop position disagrees with the rotor reference");
    }
    if (stall.update(rotorError >= 0.0, now, sample, AUTO_STALL_MAX_SPEED_RPS)) {
      blockedDirection = rotorError >= 0.0 ? Direction.UP : Direction.DOWN;
      return inhibit("RB stopped on stall or excessive holding current");
    }
    double error = Math.max(Math.abs(rotorError), Math.abs(TOP_HOLD_UP_ROTATIONS - position.id11UpRotations()));
    boolean nearTarget = error <= TOP_HOLD_TOLERANCE_ROTATIONS;
    if (nearTarget) {
      autoProgress = Double.NaN;
    } else if (Double.isNaN(autoProgress) || -error >= autoProgress + AUTO_MIN_PROGRESS_ROTATIONS) {
      autoProgress = -error;
      autoProgressTime = now;
    } else if (now - autoProgressTime >= TOP_HOLD_NO_PROGRESS_SECONDS) {
      return inhibit("RB stopped. Elevator made no progress toward target");
    }

    StatusCode followerResult = follower.setControl(follow);
    if (!followerResult.isOK()) return inhibit("ID 11 follower command failed: " + followerResult);
    // Taper upward assistance to zero at the upper limit to avoid repeatedly cutting holding voltage.
    double upperClearance = position.remainingToLimit(true);
    double gravityVolts = TOP_HOLD_KG_VOLTS
        * MathUtil.clamp(upperClearance / TOP_HOLD_GRAVITY_TAPER_ROTATIONS, 0.0, 1.0);
    // On this elevator negative motor output moves up.
    StatusCode leaderResult = leader.setControl(topHold.withPosition(topHoldTarget)
        .withFeedForward(gravityVolts)
        .withLimitForwardMotion(position.remainingToLimit(false) <= 0.0)
        .withLimitReverseMotion(upperClearance <= 0.0));
    if (!leaderResult.isOK()) return inhibit("ID 0 RB command failed: " + leaderResult);
    drivenDirection = rotorError >= 0.0 ? Direction.UP : Direction.DOWN;
    return nearTarget && Math.max(Math.abs(sample.id0Rps()), Math.abs(sample.id11Rps())) <= 1.0
        ? "RB holding upper position" : "RB moving to upper position";
  }

  private String prepareTopHoldFollower(ElevatorSoftLimits.Position position, double now) {
    if (Double.isNaN(topHoldFollowerStart)) topHoldFollowerStart = now;
    if (now - topHoldFollowerStart >= TOP_HOLD_FOLLOWER_TIMEOUT_SECONDS) {
      return inhibit("ID 11 follower feedback did not settle for RB");
    }
    if (!isTopHoldFollowerActive() || !position.isValid()) {
      topHoldFollowerReady = Double.NaN;
    } else if (Double.isNaN(topHoldFollowerReady)) {
      topHoldFollowerReady = now;
    } else if (now - topHoldFollowerReady >= TOP_HOLD_FOLLOWER_READY_SECONDS
        && followerPosition.getTimestamp().getLatency() < TOP_HOLD_FOLLOWER_READY_SECONDS
        && followerPolarity.getTimestamp().getLatency() < TOP_HOLD_FOLLOWER_READY_SECONDS) {
      return null;
    }

    StatusCode leaderResult = leader.setControl(neutral);
    if (!leaderResult.isOK()) return inhibit("ID 0 neutral command failed: " + leaderResult);
    StatusCode followerResult = follower.setControl(follow);
    if (!followerResult.isOK()) return inhibit("ID 11 follower command failed: " + followerResult);
    return "Waiting for ID 11 follower position feedback";
  }

  private boolean isTopHoldFollowerActive() {
    return isFresh(followerMode) && followerMode.getValue() == ControlModeValue.Follower;
  }

  private void cancelTopHold() {
    if (!topHoldActive) return;
    topHoldActive = false;
    topHoldFollowerStart = Double.NaN;
    topHoldFollowerReady = Double.NaN;
    drivenDirection = null;
    autoProgress = Double.NaN;
  }

  private String updateAutomatic(ElevatorStallDetector.Sample sample,
                                 ElevatorSoftLimits.Position position, double now) {
    if (blockedDirection != null) return inhibit("Stall detected. Inspect before restarting auto");
    if (!Double.isNaN(reverseNeutralSince)) {
      double elapsed = now - reverseNeutralSince;
      if (elapsed >= AUTO_REVERSE_SETTLE_TIMEOUT_SECONDS) {
        return inhibit("Current/speed did not settle. Auto reverse cancelled");
      }
      if (elapsed < AUTO_REVERSE_DWELL_SECONDS || !isAutomaticReverseReady(sample)) {
        return stopMotors("Soft limit reached. Waiting for current and speed to settle");
      }
      reverseNeutralSince = Double.NaN;
    }

    boolean upward = automaticDirection == Direction.UP;
    double remaining = position.remainingToLimit(upward, AUTO_LOWER_MARGIN_ROTATIONS);
    if (remaining <= 0.0) {
      automaticDirection = automaticDirection.opposite();
      reverseNeutralSince = now;
      autoProgress = Double.NaN;
      return stopMotors(upward ? "Upper soft limit reached" : "Lower soft limit reached");
    }

    double progress = position.progress(upward);
    if (Double.isNaN(autoProgress) || progress >= autoProgress + AUTO_MIN_PROGRESS_ROTATIONS) {
      autoProgress = progress;
      autoProgressTime = now;
    } else if (now - autoProgressTime >= AUTO_NO_PROGRESS_SECONDS) {
      return inhibit("Auto stopped. Elevator made no encoder progress");
    }
    return commandMotion(automaticDirection, true, sample, now, approachDuty(remaining));
  }

  private boolean isAutomaticReverseReady(ElevatorStallDetector.Sample sample) {
    if (stall.settled(sample, AUTO_STALL_MAX_SPEED_RPS)) return true;
    // After neutral at the top, gravity can already be moving the lift in the next direction.
    double followerUpRps = softLimits.followerUpwardRate(followerInReferencePolarity(sample.id11Rps()));
    return automaticDirection == Direction.DOWN && sample.id0Rps() > 0.0 && followerUpRps < 0.0
        && stall.settled(sample, AUTO_DESCENT_HANDOFF_MAX_RPS);
  }

  private String commandManual(Direction direction, ElevatorSoftLimits.Position position,
                               ElevatorStallDetector.Sample sample, double now) {
    if (position == null) return commandMotion(direction, false, sample, now, SPEED);
    if (!position.isValid()) {
      return inhibit("Rotor positions disagree or are outside calibrated travel. Inspect drive");
    }
    boolean upward = direction == Direction.UP;
    double maxRotorSpeed = Math.max(Math.abs(sample.id0Rps()), Math.abs(sample.id11Rps()));
    if (position.shouldStopBeforeLimit(upward, maxRotorSpeed)) {
      return inhibit(upward ? "Upper manual soft limit reached" : "Lower manual soft limit reached",
          AutoExit.NORMAL);
    }
    return commandMotion(direction, false, sample, now, approachDuty(position.remainingToLimit(upward)));
  }

  private static double approachDuty(double remainingRotations) {
    return AUTO_NEAR_LIMIT_DUTY + (SPEED - AUTO_NEAR_LIMIT_DUTY)
        * Math.min(remainingRotations / AUTO_SLOWDOWN_ROTATIONS, 1.0);
  }

  private String commandMotion(Direction direction, boolean automatic,
                               ElevatorStallDetector.Sample sample, double now, double duty) {
    if (blockedDirection == direction) {
      return inhibit("Stall while driving " + direction.label() + ". Inspect before moving away");
    }
    double stallSpeed = automatic ? AUTO_STALL_MAX_SPEED_RPS : STALL_MAX_SPEED_RPS;
    if (drivenDirection != direction) {
      // Start with new CAN evidence for this powered direction.
      stall.reset(sample);
    } else if (stall.update(direction == Direction.UP, now, sample, stallSpeed)) {
      blockedDirection = direction;
      return inhibit("Stall while driving " + direction.label() + ". Motion stopped");
    }

    StatusCode followerResult = follower.setControl(follow);
    if (!followerResult.isOK()) return inhibit("ID 11 follower command failed: " + followerResult);
    double output = (direction == Direction.UP ? 1.0 : -1.0) * UP_OUTPUT_SIGN * duty;
    StatusCode leaderResult = leader.setControl(drive.withOutput(output));
    if (!leaderResult.isOK()) return inhibit("ID 0 drive command failed: " + leaderResult);
    drivenDirection = direction;
    blockedDirection = null;
    return (automatic ? "Automatic " : "Manual ") + direction.label();
  }

  private ElevatorStallDetector.Sample motorSample() {
    return new ElevatorStallDetector.Sample(leaderCurrent.getValue().in(Amps), followerCurrent.getValue().in(Amps),
        leaderSpeed.getValue().in(RotationsPerSecond), followerSpeed.getValue().in(RotationsPerSecond),
        leaderCurrent.getTimestamp().getTime(), followerCurrent.getTimestamp().getTime(),
        leaderSpeed.getTimestamp().getTime(), followerSpeed.getTimestamp().getTime());
  }

  private String readyStatus() {
    if (blockedDirection != null) {
      return "Stall while driving " + blockedDirection.label() + ". Inspect before moving away";
    }
    return softLimits == null ? "Ready for manual. Set lower reference for X/RB"
        : "Ready for manual, X position auto, and RB hold";
  }

  private void publishMotorTelemetry(boolean positionFresh) {
    SmartDashboard.putNumber("Elevator/ID0StatorCurrentAmps",
        isFresh(leaderCurrent) ? leaderCurrent.getValue().in(Amps) : Double.NaN);
    SmartDashboard.putNumber("Elevator/ID11StatorCurrentAmps",
        isFresh(followerCurrent) ? followerCurrent.getValue().in(Amps) : Double.NaN);
    SmartDashboard.putNumber("Elevator/ID0RotorVelocityRps",
        isFresh(leaderSpeed) ? leaderSpeed.getValue().in(RotationsPerSecond) : Double.NaN);
    SmartDashboard.putNumber("Elevator/ID11RotorVelocityRps",
        isFresh(followerSpeed) ? followerSpeed.getValue().in(RotationsPerSecond) : Double.NaN);
    SmartDashboard.putBoolean("Elevator/Stall candidate", stall.hasCandidate());
    SmartDashboard.putBoolean("Elevator/Soft limits referenced", softLimits != null);
    SmartDashboard.putString("Elevator/ID11 control mode",
        isFresh(followerMode) ? followerMode.getValue().toString() : "Unavailable");
    SmartDashboard.putNumber("Elevator/ID0RotorPositionRotations",
        isFresh(leaderPosition) ? leaderPosition.getValue().in(Rotations) : Double.NaN);
    SmartDashboard.putNumber("Elevator/ID11RotorPositionRotations",
        isFresh(followerPosition) ? followerPosition.getValue().in(Rotations) : Double.NaN);
    ElevatorSoftLimits.Position position = positionFresh && softLimits != null ? relativePosition() : null;
    SmartDashboard.putNumber("Elevator/ID0UpFromLowerRotations",
        position == null ? Double.NaN : position.id0UpRotations());
    SmartDashboard.putNumber("Elevator/ID11UpFromLowerRotations",
        position == null ? Double.NaN : position.id11UpRotations());
  }

  private boolean hasFreshMotorTelemetry() {
    return isFresh(leaderCurrent) && isFresh(followerCurrent)
        && isFresh(leaderSpeed) && isFresh(followerSpeed);
  }

  private static boolean hasFreshSupply(StatusSignal<Voltage> signal) {
    return isFresh(signal) && signal.getValueAsDouble() > 0.0;
  }

  private static boolean isFresh(BaseStatusSignal signal) {
    return signal.getStatus().isOK() && signal.getTimestamp().isValid()
        && signal.getTimestamp().getLatency() < MAX_SIGNAL_AGE_SECONDS
        && Double.isFinite(signal.getValueAsDouble());
  }

  private void cancelAutomatic(String reason, AutoExit exit) {
    boolean wasAutomatic = automaticRunning;
    automaticRunning = false;
    reverseNeutralSince = Double.NaN;
    autoProgress = Double.NaN;
    if (!wasAutomatic) return;
    drivenDirection = null;

    SmartDashboard.putString("Elevator/Last auto exit", reason);
    if (exit == AutoExit.FAULT) {
      // Capture after the neutral requests. Counts and voltage are diagnostic, not proof of a safe stop.
      var can = RobotController.getCANStatus();
      SmartDashboard.putString("Elevator/Last auto fault CAN",
          "t_s=" + Timer.getFPGATimestamp() + ", bus_pct=" + (100.0 * can.percentBusUtilization)
              + ", busOff=" + can.busOffCount + ", txFull=" + can.txFullCount
              + ", rxErrors=" + can.receiveErrorCount + ", txErrors=" + can.transmitErrorCount
              + ", roboRIO_V=" + RobotController.getBatteryVoltage()
              + ", brownout=" + RobotController.isBrownedOut());
      SmartDashboard.putString("Elevator/Last auto fault", reason);
    }
  }

  private String inhibit(String reason) {
    return inhibit(reason, AutoExit.FAULT);
  }

  private String inhibit(String reason, AutoExit exit) {
    readyForPress = false;
    return stopMotors(reason, exit);
  }

  private String stopMotors(String reason) {
    return stopMotors(reason, AutoExit.NONE);
  }

  private String stopMotors(String reason, AutoExit exit) {
    cancelTopHold();
    drivenDirection = null;
    stall.reset(null);
    StatusCode leaderResult = leader.setControl(neutral);
    StatusCode followerResult = follower.setControl(neutral);
    if (DriverStation.isTeleopEnabled() && (!leaderResult.isOK() || !followerResult.isOK())) {
      readyForPress = false;
      reason += "; neutral request ID 0=" + leaderResult + ", ID 11=" + followerResult;
      exit = AutoExit.FAULT;
    }
    if (exit != AutoExit.NONE) cancelAutomatic(reason, exit);
    return reason;
  }
}
