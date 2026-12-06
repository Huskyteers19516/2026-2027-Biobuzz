package org.firstinspires.ftc.teamtestcode.other.robot.launcher;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamtestcode.other.robot.pedroPathing.Constants;

import java.util.ArrayList;
import java.util.List;

@Configurable
public class Launcher {

    public enum ControlMode { CUSTOM, HUB_PIDF }

    public enum State { OFF, SPINNING_UP, READY, FEEDING, CLOSING, RECOVERING, MANUAL_OPEN }

    public static double DEFAULT_TARGET_VELOCITY = 1000.0;
    public static final double MIN_TARGET_VELOCITY = 500.0;
    public static final double MAX_TARGET_VELOCITY = 2800.0;

    public static final ControlMode DEFAULT_CONTROL_MODE = ControlMode.CUSTOM;
    public static final double NOMINAL_VOLTAGE = 12.0;
    public static double DEFAULT_KS = 0.04;
    public static double DEFAULT_KV = 1.0 / 2600.0;
    public static double DEFAULT_KP = 0.0015;
    public static double DEFAULT_KI = 0.0005;
    public static double INTEGRAL_ZONE = 100.0;
    public static double INTEGRAL_LIMIT = 0.15;

    public static final boolean DEFAULT_RECOVERY_BOOST = true;
    public static double RECOVERY_BOOST_ENTER = 100.0;
    public static double RECOVERY_BOOST_EXIT = 70.0;

    public static final boolean HUB_OVERRIDE_PIDF = false;
    public static final double HUB_P = 10.0;
    public static final double HUB_I = 3.0;
    public static final double HUB_D = 0.0;
    public static final double HUB_F = 0.0;

    public static double DEFAULT_READY_TOLERANCE = 30.0;
    public static double READY_ABOVE_TOLERANCE = 12.0;
    public static double READY_MAX_DRIFT = 15.0;
    public static double BRAKE_ERROR = 50.0;
    public static double BRAKE_POWER = 0.25;
    public static double FIRST_BALL_TRIM = -35.0;
    public static double SECOND_BALL_TRIM = -20.0;
    public static double SEQUENCE_RESET_SECONDS = 1.0;
    public static double STREAM_OPEN_SECONDS = 0.9;
    public static double DEFAULT_READY_STABLE_SECONDS = 0.12;
    public static int READY_FILTER_SAMPLES = 4;
    public static double DEFAULT_SHOT_DETECT_DROP = 60.0;
    public static final int SHOT_DETECT_SAMPLES = 2;
    public static double BIG_DIP_FACTOR = 2.0;
    public static double MIN_FEED_DETECT_SECONDS = 0.05;
    public static double DEFAULT_FEED_MAX_SECONDS = 0.8;
    public static final double MIN_FIRE_VELOCITY = 300.0;
    public static final double TELEOP_QUEUE_EXPIRE_SECONDS = 3.0;
    public static double TELEOP_READY_TIMEOUT_SECONDS = 1.5;
    public static final int BURST_SIZE = 3;
    public static double DEFAULT_PENDING_STAGING_POWER = 0.4;
    public static double DEFAULT_BLOCKER_CLOSE_SECONDS = 0.15;
    public static double DEFAULT_FEED_TRANSFER_POWER = 1.0;
    public static double DEFAULT_FEED_SETPOINT_BOOST = 0.0;
    public static double DEFAULT_FEED_SETPOINT_BOOST_RAMP_SECONDS = 0.3;
    public static double DEFAULT_BURST_BOOST = 0.0;
    public static double DEFAULT_CLOSING_TRANSFER_POWER = 0.0;
    public static double COUNTER_WHEEL_RATIO = 1.5;
    public static boolean COUNTER_WHEEL_CUSTOM_CONTROL = true;
    public static double COUNTER_KS = 0.04;
    public static double COUNTER_KV = 1.0 / 2600.0;
    public static double COUNTER_KP = 0.0015;
    public static double COUNTER_KI = 0.0005;
    public static boolean COUNTER_WHEEL_READY_GATE = true;
    public static double COUNTER_READY_TOLERANCE_FRACTION = 0.03;
    public static double COUNTER_READY_ABOVE_FRACTION = 0.015;
    public static double COUNTER_READY_MAX_WAIT_SECONDS = 0.8;

    public static double AUTO_TARGET_VELOCITY = 1200.0;
    public static double AUTO_READY_TIMEOUT_SECONDS = 2.5;
    public static double AUTO_SHOT_TIMEOUT_SECONDS = 4.0;
    public static double PULSE_SPINUP_SECONDS = 2.5;
    public static double PULSE_OPEN_SECONDS = 0.4;
    public static double PULSE_RECOVER_SECONDS = 1.0;
    public static final double PULSE_TRANSFER_POWER = 1.0;
    public static final double PULSE_INTAKE_POWER = 1.0;
    public static final boolean AUTO_KEEP_SPINNING = false;
    public static final double AUTO_FEED_INTAKE_POWER = 1.0;
    public static double AUTO_STAGING_TRANSFER_POWER = 0.4;
    public static final int AUTO_EXTRA_ATTEMPTS = 2;

    public static final double SOURCE_DEFAULT_TARGET_VELOCITY = DEFAULT_TARGET_VELOCITY;
    public static final double SOURCE_DEFAULT_KP = DEFAULT_KP;
    public static final double SOURCE_DEFAULT_KI = DEFAULT_KI;
    public static final double SOURCE_DEFAULT_KV = DEFAULT_KV;
    public static final double SOURCE_DEFAULT_KS = DEFAULT_KS;
    public static final double SOURCE_DEFAULT_READY_TOLERANCE = DEFAULT_READY_TOLERANCE;
    public static final double SOURCE_DEFAULT_READY_STABLE_SECONDS = DEFAULT_READY_STABLE_SECONDS;
    public static final double SOURCE_DEFAULT_SHOT_DETECT_DROP = DEFAULT_SHOT_DETECT_DROP;
    public static final double SOURCE_DEFAULT_FEED_MAX_SECONDS = DEFAULT_FEED_MAX_SECONDS;
    public static final double SOURCE_DEFAULT_FEED_TRANSFER_POWER = DEFAULT_FEED_TRANSFER_POWER;
    public static final double SOURCE_DEFAULT_PENDING_STAGING_POWER = DEFAULT_PENDING_STAGING_POWER;
    public static final double SOURCE_DEFAULT_BLOCKER_CLOSE_SECONDS = DEFAULT_BLOCKER_CLOSE_SECONDS;
    public static final double SOURCE_DEFAULT_FEED_SETPOINT_BOOST = DEFAULT_FEED_SETPOINT_BOOST;
    public static final double SOURCE_RECOVERY_BOOST_ENTER = RECOVERY_BOOST_ENTER;
    public static final double SOURCE_RECOVERY_BOOST_EXIT = RECOVERY_BOOST_EXIT;

    private static final double VOLTAGE_READ_SECONDS = 0.1;
    private static final double VOLTAGE_FILTER = 0.3;
    private static final double MIN_VALID_VOLTAGE = 7.0;
    private static final double ENCODER_FAULT_POWER = 0.5;
    private static final double ENCODER_FAULT_VELOCITY = 50.0;
    private static final double ENCODER_FAULT_SECONDS = 1.0;
    private static final double FAULT_SPINUP_SECONDS = 2.0;
    private static final double FAULT_RECOVERY_SECONDS = 1.0;
    private static final double ENCODER_REVERSED_SECONDS = 0.5;
    private static final int SHOT_HISTORY = 50;
    private static final double REWRITE_SECONDS = 0.25;

    public static final class Shot {
        public final int number;
        public final double startTime;
        public final double target;
        public final double preVelocity;
        public final double voltage;
        public final boolean forced;
        public double preCounterVelocity = 0.0;
        public double counterTarget = 0.0;
        public int burstIndex = 0;
        public int burstSize = 0;
        public int streamBalls = 0;
        public ControlMode mode;
        public boolean recoveryBoost;
        public double kS;
        public double kV;
        public double kP;
        public double kI;
        public double feedSetpointBoost;
        public double burstBoost;
        public double readyTolerance;
        public double shotDetectDrop;
        public double feedMaxSeconds;
        public double feedTransferPower;
        public double pendingStagingPower;
        public boolean detected = false;
        public double detectSeconds = -1.0;
        public double feedSeconds = 0.0;
        public double minVelocity;
        public double endTime = -1.0;
        public double recoverySeconds = -1.0;
        public boolean complete = false;
        public String mark = "";

        Shot(int number, double startTime, double target, double preVelocity, double voltage, boolean forced) {
            this.number = number;
            this.startTime = startTime;
            this.target = target;
            this.preVelocity = preVelocity;
            this.voltage = voltage;
            this.forced = forced;
            this.minVelocity = preVelocity;
        }

        public double dip() {
            return preVelocity - minVelocity;
        }

        public String summary() {
            return String.format("#%d%s%s pre %.0f/%.0f cw %.0f/%.0f dip %.0f %s rec %s%s%s",
                    number, burstIndex > 0 ? String.format(" (%d/%d)", burstIndex, burstSize) : "",
                    streamBalls > 0 ? String.format(" STREAM x%d", streamBalls) : "",
                    preVelocity, target, preCounterVelocity, counterTarget, dip(),
                    detected ? String.format("det %.2fs", detectSeconds) : "NO DIP",
                    recoverySeconds >= 0 ? String.format("%.2fs", recoverySeconds) : "...",
                    forced ? " FORCED" : "",
                    mark.isEmpty() ? "" : " " + mark);
        }
    }

    private final DcMotorEx outtake;
    private final DcMotorEx counterWheel;
    private final DcMotor transfer;
    private final Servo blocker;
    private VoltageSensor voltageSensor = null;
    private final ElapsedTime clock = new ElapsedTime();

    public double kS = DEFAULT_KS;
    public double kV = DEFAULT_KV;
    public double kP = DEFAULT_KP;
    public double kI = DEFAULT_KI;
    public boolean recoveryBoost = DEFAULT_RECOVERY_BOOST;
    public double recoveryBoostEnter = RECOVERY_BOOST_ENTER;
    public double recoveryBoostExit = RECOVERY_BOOST_EXIT;
    public double readyTolerance = DEFAULT_READY_TOLERANCE;
    public double readyAboveTolerance = READY_ABOVE_TOLERANCE;
    public double readyStableSeconds = DEFAULT_READY_STABLE_SECONDS;
    public double shotDetectDrop = DEFAULT_SHOT_DETECT_DROP;
    public double feedMaxSeconds = DEFAULT_FEED_MAX_SECONDS;
    public double blockerCloseSeconds = DEFAULT_BLOCKER_CLOSE_SECONDS;
    public double feedTransferPower = DEFAULT_FEED_TRANSFER_POWER;
    public double pendingStagingPower = DEFAULT_PENDING_STAGING_POWER;
    private boolean blockerControl = true;
    public double feedSetpointBoost = DEFAULT_FEED_SETPOINT_BOOST;
    public double feedSetpointBoostRampSeconds = DEFAULT_FEED_SETPOINT_BOOST_RAMP_SECONDS;
    public double burstBoost = DEFAULT_BURST_BOOST;
    public double closingTransferPower = DEFAULT_CLOSING_TRANSFER_POWER;
    public double counterWheelRatio = COUNTER_WHEEL_RATIO;
    public double readyTimeoutSeconds = Double.POSITIVE_INFINITY;
    public double queueExpireSeconds = Double.POSITIVE_INFINITY;

    private ControlMode controlMode;
    public boolean sequenceTrim = false;
    public boolean streamBurst = false;
    private int sequenceShots = 0;
    private double lastWantAt = -1.0;
    private double targetVelocity = DEFAULT_TARGET_VELOCITY;
    private boolean enabled = false;
    private boolean firingHeld = false;
    private boolean manualOpen = false;
    private boolean fireAllowed = true;
    private int queuedShots = 0;
    private double stagingTransferPower = 0.0;
    private Double openLoopPower = null;

    private State state = State.OFF;
    private double now = 0.0;
    private double lastTime = 0.0;
    private double measured = 0.0;
    private double commandedVelocity = 0.0;
    private double power = 0.0;
    private double integral = 0.0;
    private boolean boosting = false;
    private double voltage = NOMINAL_VOLTAGE;
    private double lastVoltageRead = -1.0;
    private double inWindowSince = -1.0;
    private boolean ready = false;
    private double waitingSince = -1.0;
    private double enabledSince = -1.0;
    private double spinUpSeconds = -1.0;
    private double stateSince = 0.0;
    private boolean encoderFault = false;
    private double faultSince = -1.0;
    private double faultReadyAt = Double.POSITIVE_INFINITY;
    private boolean encoderReversed = false;
    private double reversedSince = -1.0;
    private int detectCount = 0;
    private double queuedAt = -1.0;
    private int burstSize = 0;
    private int burstFired = 0;
    private double lastPowerWritten = Double.NaN;
    private double lastVelocityWritten = Double.NaN;
    private double lastTransferWritten = Double.NaN;
    private double powerWrittenAt = -1.0;
    private double velocityWrittenAt = -1.0;
    private double transferWrittenAt = -1.0;
    private double counterTarget = 0.0;
    private double counterMeasured = 0.0;
    private double lastCounterWritten = Double.NaN;
    private double counterWrittenAt = -1.0;
    private double counterPower = 0.0;
    private double lastBlockerWritten = Double.NaN;
    private double blockerWrittenAt = -1.0;
    private double counterIntegral = 0.0;
    private boolean counterBoosting = false;
    private boolean counterCustomActive = false;
    private boolean counterFault = false;
    private double counterFaultSince = -1.0;
    private boolean counterReady = true;
    private boolean counterGateSkipped = false;
    private double mainReadySince = -1.0;
    private double counterWaitSince = -1.0;
    private boolean mainReadyNow = false;
    private boolean inWindowNow = false;
    private final double[] velocitySamples = new double[8];
    private int velocitySampleCount = 0;
    private int velocitySampleIndex = 0;
    private double filteredVelocity = 0.0;
    private final double[] counterSamples = new double[8];
    private int counterSampleCount = 0;
    private int counterSampleIndex = 0;
    private double filteredCounter = 0.0;
    private double windowStartVelocity = 0.0;

    private int shotsAttempted = 0;
    private int shotsDetected = 0;
    private Shot activeShot = null;
    private final List<Shot> history = new ArrayList<>();

    public Launcher(HardwareMap hardwareMap) {
        for (LynxModule module : hardwareMap.getAll(LynxModule.class)) {
            module.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
        for (VoltageSensor sensor : hardwareMap.voltageSensor) {
            if (voltageSensor == null && sensor.getVoltage() > MIN_VALID_VOLTAGE) {
                voltageSensor = sensor;
            }
        }

        outtake = hardwareMap.get(DcMotorEx.class, Constants.OUTTAKE);
        outtake.setDirection(Constants.OUTTAKE_DIRECTION);
        outtake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        outtake.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        counterWheel = hardwareMap.tryGet(DcMotorEx.class, Constants.COUNTER_WHEEL);
        if (counterWheel != null) {
            counterWheel.setDirection(Constants.COUNTER_WHEEL_DIRECTION);
            counterWheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            counterWheel.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            applyCounterMode();
        }

        transfer =hardwareMap.get(DcMotor.class, Constants.TRANSFER);
        transfer.setDirection(Constants.TRANSFER_DIRECTION);
        transfer.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        transfer.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        transfer.setPower(0.0);

        blocker = hardwareMap.get(Servo.class, Constants.OUTTAKE_BLOCKER);

        setControlMode(DEFAULT_CONTROL_MODE);
        outtake.setPower(0.0);
        readVoltage();
        clock.reset();
    }

    public void setControlMode(ControlMode mode) {
        controlMode = mode;
        integral = 0.0;
        boosting = false;
        lastPowerWritten = Double.NaN;
        lastVelocityWritten = Double.NaN;
        if (mode == ControlMode.HUB_PIDF) {
            outtake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            if (HUB_OVERRIDE_PIDF) {
                outtake.setVelocityPIDFCoefficients(HUB_P, HUB_I, HUB_D, HUB_F);
            }
        } else {
            outtake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
    }

    private void applyCounterMode() {
        counterCustomActive = COUNTER_WHEEL_CUSTOM_CONTROL;
        counterIntegral = 0.0;
        counterBoosting = false;
        lastCounterWritten = Double.NaN;
        if (counterCustomActive) {
            counterWheel.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            counterWheel.setPower(0.0);
        } else {
            counterWheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            counterWheel.setVelocity(0.0);
        }
    }

    public ControlMode controlMode() {
        return controlMode;
    }

    public PIDFCoefficients hubCoefficients() {
        return outtake.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER);
    }

    public void setTargetVelocity(double ticksPerSecond) {
        targetVelocity = Range.clip(ticksPerSecond, MIN_TARGET_VELOCITY, MAX_TARGET_VELOCITY);
    }

    public double targetVelocity() {
        return targetVelocity;
    }

    public boolean burstBoostActive() {
        if (burstBoost == 0.0) {
            return false;
        }
        if (queuedShots > 0) {
            return burstSize > 1;
        }
        return state == State.FEEDING && activeShot != null && activeShot.burstSize > 1;
    }

    public double shotTargetVelocity() {
        double trim = ballTrim();
        if (!burstBoostActive()) {
            return Range.clip(targetVelocity + trim, MIN_TARGET_VELOCITY, MAX_TARGET_VELOCITY);
        }
        return Range.clip(targetVelocity + burstBoost + trim, MIN_TARGET_VELOCITY, MAX_TARGET_VELOCITY);
    }

    public double ballTrim() {
        if (!sequenceTrim) {
            return 0.0;
        }
        int index = state == State.FEEDING ? sequenceShots - 1 : sequenceShots;
        if (index <= 0) {
            return FIRST_BALL_TRIM;
        }
        return index == 1 ? SECOND_BALL_TRIM : 0.0;
    }

    public int sequenceIndex() {
        return sequenceShots;
    }

    public void spinUp() {
        if (!enabled) {
            encoderReversed = false;
            reversedSince = -1.0;
            if (encoderFault) {
                faultReadyAt = now + FAULT_SPINUP_SECONDS;
            }
            enabled = true;
            enabledSince = now;
            spinUpSeconds = -1.0;
            inWindowSince = -1.0;
            mainReadySince = -1.0;
            ready = false;
        }
    }

    public void stop() {
        enabled = false;
        firingHeld = false;
        queuedShots = 0;
        waitingSince = -1.0;
        if (activeShot != null && !activeShot.complete) {
            if (state == State.FEEDING) {
                finishFeed(false);
            }
            activeShot.complete = true;
        }
        setState(State.OFF);
    }

    public void toggle() {
        if (enabled) {
            stop();
        } else {
            spinUp();
        }
    }

    public void requestShots(int count) {
        if (count <= 0) {
            return;
        }
        spinUp();
        if (queuedShots == 0) {
            queuedAt = now;
            burstSize = 0;
            burstFired = 0;
        }
        queuedShots += count;
        burstSize += count;
    }

    public void setFiring(boolean held) {
        if (held) {
            spinUp();
        }
        firingHeld = held;
    }

    public void cancelShots() {
        queuedShots = 0;
        firingHeld = false;
        waitingSince = -1.0;
    }

    public void setStagingTransferPower(double power) {
        stagingTransferPower = Range.clip(power, -1.0, 1.0);
    }

    public void setManualBlockerOpen(boolean open) {
        manualOpen = open;
    }

    public void setFireAllowed(boolean allowed) {
        fireAllowed = allowed;
    }

    public void setOpenLoopPower(Double power) {
        openLoopPower = power;
        integral = 0.0;
        boosting = false;
    }

    public void setReadyTimeoutSeconds(double seconds) {
        readyTimeoutSeconds = seconds;
    }

    public void setQueueExpireSeconds(double seconds) {
        queueExpireSeconds = seconds;
    }

    public void sense() {
        now = clock.seconds();
        lastTime = now;
        measured = outtake.getVelocity();
        counterMeasured = counterWheel != null ? counterWheel.getVelocity() : 0.0;
        recordVelocity(measured);
        recordCounter(counterMeasured);
        if (lastVoltageRead < 0 || now - lastVoltageRead >= VOLTAGE_READ_SECONDS) {
            readVoltage();
        }
    }

    private void recordVelocity(double value) {
        int size = Math.max(1, Math.min(velocitySamples.length, READY_FILTER_SAMPLES));
        velocitySamples[velocitySampleIndex % velocitySamples.length] = value;
        velocitySampleIndex = (velocitySampleIndex + 1) % velocitySamples.length;
        velocitySampleCount = Math.min(velocitySampleCount + 1, velocitySamples.length);
        int count = Math.min(size, velocitySampleCount);
        double sum = 0.0;
        for (int i = 1; i <= count; i++) {
            sum += velocitySamples[(velocitySampleIndex - i + velocitySamples.length) % velocitySamples.length];
        }
        filteredVelocity = sum / count;
    }

    private void recordCounter(double value) {
        int size = Math.max(1, Math.min(counterSamples.length, READY_FILTER_SAMPLES));
        counterSamples[counterSampleIndex % counterSamples.length] = value;
        counterSampleIndex = (counterSampleIndex + 1) % counterSamples.length;
        counterSampleCount = Math.min(counterSampleCount + 1, counterSamples.length);
        int count = Math.min(size, counterSampleCount);
        double sum = 0.0;
        for (int i = 1; i <= count; i++) {
            sum += counterSamples[(counterSampleIndex - i + counterSamples.length) % counterSamples.length];
        }
        filteredCounter = sum / count;
    }

    public void update() {
        double previous = lastTime;
        sense();
        double dt = Math.max(0.0, now - previous);

        updateReady();
        updateState();
        writeMechanism();
        writeFlywheel(dt);
        writeCounterWheel(dt);
        updateEncoderFault();
    }

    private void writeCounterWheel(double dt) {
        if (counterWheel == null) {
            return;
        }
        if (counterCustomActive != COUNTER_WHEEL_CUSTOM_CONTROL) {
            applyCounterMode();
        }
        double follow = openLoopPower != null ? Math.max(0.0, measured) : commandedVelocity;
        counterTarget = encoderReversed ? 0.0 : Range.clip(follow * counterWheelRatio, 0.0, MAX_TARGET_VELOCITY);
        if (!counterCustomActive) {
            counterPower = 0.0;
            if (stale(counterTarget, lastCounterWritten, counterWrittenAt)) {
                counterWheel.setVelocity(counterTarget);
                lastCounterWritten = counterTarget;
                counterWrittenAt = now;
            }
            return;
        }
        if (counterTarget <= 0.0) {
            counterIntegral = 0.0;
            counterBoosting = false;
            counterPower = 0.0;
        } else {
            double feedforward = (COUNTER_KS + COUNTER_KV * counterTarget) * NOMINAL_VOLTAGE / voltage;
            if (counterFault) {
                counterIntegral = 0.0;
                counterBoosting = false;
                counterPower = Range.clip(feedforward, 0.0, 1.0);
            } else {
                double error = counterTarget - counterMeasured;
                if (!shotDisturbed() && Math.abs(error) <= INTEGRAL_ZONE * counterWheelRatio) {
                    counterIntegral = Range.clip(counterIntegral + COUNTER_KI * error * dt, -INTEGRAL_LIMIT, INTEGRAL_LIMIT);
                }
                double boostError = Math.min(error, counterTarget - filteredCounter);
                if (recoveryBoost) {
                    if (boostError > recoveryBoostEnter * counterWheelRatio) {
                        counterBoosting = true;
                    } else if (error < recoveryBoostExit * counterWheelRatio) {
                        counterBoosting = false;
                    }
                } else {
                    counterBoosting = false;
                }
                if (filteredCounter - counterTarget > BRAKE_ERROR * counterWheelRatio) {
                    counterIntegral = Math.min(counterIntegral, 0.0);
                    counterPower = -BRAKE_POWER;
                } else {
                    counterPower = counterBoosting ? 1.0
                            : Range.clip(feedforward + COUNTER_KP * error + counterIntegral, 0.0, 1.0);
                }
            }
        }
        if (stale(counterPower, lastCounterWritten, counterWrittenAt)) {
            counterWheel.setPower(counterPower);
            lastCounterWritten = counterPower;
            counterWrittenAt = now;
        }
        updateCounterFault();
    }

    private void updateCounterFault() {
        boolean driving = counterPower >= ENCODER_FAULT_POWER;
        if (driving && counterMeasured < ENCODER_FAULT_VELOCITY) {
            if (counterFaultSince < 0) {
                counterFaultSince = now;
            } else if (now - counterFaultSince >= ENCODER_FAULT_SECONDS) {
                counterFault = true;
            }
        } else {
            counterFaultSince = -1.0;
            if (counterMeasured >= ENCODER_FAULT_VELOCITY) {
                counterFault = false;
            }
        }
    }

    private boolean counterAtSpeed() {
        if (counterWheel == null || !COUNTER_WHEEL_READY_GATE || counterFault || counterTarget <= 0.0) {
            return true;
        }
        double below = Math.max(readyTolerance, COUNTER_READY_TOLERANCE_FRACTION * counterTarget);
        double above = Math.max(readyAboveTolerance, COUNTER_READY_ABOVE_FRACTION * counterTarget);
        double error = filteredCounter - counterTarget;
        return error >= -below && error <= above;
    }

    private void updateReady() {
        if (!enabled || encoderReversed || targetVelocity < MIN_FIRE_VELOCITY) {
            inWindowSince = -1.0;
            mainReadySince = -1.0;
            counterWaitSince = -1.0;
            counterReady = true;
            counterGateSkipped = false;
            mainReadyNow = false;
            inWindowNow = false;
            ready = false;
            return;
        }
        boolean mainReady;
        if (encoderFault) {
            mainReady = now >= faultReadyAt;
        } else {
            double error = filteredVelocity - shotTargetVelocity();
            boolean inWindow = error >= -readyTolerance && error <= readyAboveTolerance;
            inWindowNow = inWindow;
            if (!inWindow) {
                inWindowSince = -1.0;
            } else if (inWindowSince < 0 || Math.abs(filteredVelocity - windowStartVelocity) > READY_MAX_DRIFT) {
                inWindowSince = now;
                windowStartVelocity = filteredVelocity;
            }
            mainReady = inWindow && now - inWindowSince >= readyStableSeconds;
        }
        if (!mainReady) {
            mainReadySince = -1.0;
        } else if (mainReadySince < 0) {
            mainReadySince = now;
        }
        mainReadyNow = mainReady;
        counterReady = counterAtSpeed();
        boolean wantShot = queuedShots > 0 || firingHeld;
        if (!wantShot || counterReady) {
            counterWaitSince = -1.0;
        } else if (mainReady && counterWaitSince < 0) {
            counterWaitSince = now;
        }
        counterGateSkipped = mainReady && !counterReady && counterWaitSince >= 0
                && now - counterWaitSince >= COUNTER_READY_MAX_WAIT_SECONDS;
        ready = mainReady && (counterReady || counterGateSkipped);
        if (ready && spinUpSeconds < 0) {
            spinUpSeconds = now - enabledSince;
        }
    }

    private void updateState() {
        if (activeShot != null && !activeShot.complete) {
            activeShot.minVelocity = Math.min(activeShot.minVelocity, measured);
        }

        if (manualOpen) {
            if (state == State.FEEDING) {
                finishFeed(false);
            }
            setState(State.MANUAL_OPEN);
            return;
        }
        if (!enabled) {
            setState(State.OFF);
            return;
        }

        if (state == State.FEEDING) {
            Shot shot = activeShot;
            double feedTime = now - shot.startTime;
            if (shot.streamBalls > 0) {
                if (!shot.detected && measured <= Math.min(shot.preVelocity, shotTargetVelocity()) - shotDetectDrop) {
                    shot.detected = true;
                    shot.detectSeconds = feedTime;
                }
                if (feedTime >= STREAM_OPEN_SECONDS) {
                    finishFeed(shot.detected);
                }
                return;
            }
            double reference = Math.min(shot.preVelocity, shotTargetVelocity());
            boolean bigDip;
            boolean dip;
            if (!encoderFault) {
                bigDip = BIG_DIP_FACTOR > 0 && measured <= reference - shotDetectDrop * BIG_DIP_FACTOR;
                dip = measured <= reference - shotDetectDrop;
                if (counterWheel != null && !counterFault && shot.counterTarget > 0) {
                    double counterReference = Math.min(shot.preCounterVelocity, shot.counterTarget);
                    double counterDrop = shotDetectDrop * counterWheelRatio;
                    bigDip = bigDip || (BIG_DIP_FACTOR > 0 && counterMeasured <= counterReference - counterDrop * BIG_DIP_FACTOR);
                    dip = dip || counterMeasured <= counterReference - counterDrop;
                }
            } else if (counterWheel != null && !counterFault && shot.preCounterVelocity > 0) {
                double counterDrop = shotDetectDrop * counterWheelRatio;
                bigDip = BIG_DIP_FACTOR > 0 && counterMeasured <= shot.preCounterVelocity - counterDrop * BIG_DIP_FACTOR;
                dip = counterMeasured <= shot.preCounterVelocity - counterDrop;
            } else {
                bigDip = false;
                dip = false;
            }
            if (feedTime < MIN_FEED_DETECT_SECONDS) {
                bigDip = false;
                dip = false;
            }
            if (dip) {
                detectCount++;
            } else {
                detectCount = 0;
            }
            if (bigDip || detectCount >= SHOT_DETECT_SAMPLES) {
                shot.detected = true;
                shot.detectSeconds = feedTime;
                finishFeed(true);
            } else if (feedTime >= feedMaxSeconds) {
                finishFeed(false);
            }
            return;
        }
        if (state == State.CLOSING) {
            if (now - stateSince >= blockerCloseSeconds) {
                setState(State.RECOVERING);
            } else {
                return;
            }
        }

        if (activeShot != null && !activeShot.complete && ready) {
            activeShot.recoverySeconds = now - activeShot.endTime;
            activeShot.complete = true;
        }

        if (!fireAllowed) {
            queuedAt = now;
            waitingSince = -1.0;
        }
        if (queuedShots > 0 && spinUpSeconds >= 0) {
            double expireFrom = Math.max(queuedAt, enabledSince + spinUpSeconds);
            if (now - expireFrom >= queueExpireSeconds) {
                queuedShots = 0;
            }
        }
        boolean wantShot = queuedShots > 0 || firingHeld;
        if (wantShot || (activeShot != null && !activeShot.complete)) {
            lastWantAt = now;
        } else if (lastWantAt >= 0 && now - lastWantAt >= SEQUENCE_RESET_SECONDS) {
            sequenceShots = 0;
            lastWantAt = -1.0;
        }
        if (!wantShot) {
            waitingSince = -1.0;
        } else if (waitingSince < 0) {
            waitingSince = now;
        }

        boolean canForce = !encoderReversed && targetVelocity >= MIN_FIRE_VELOCITY
                && filteredVelocity <= shotTargetVelocity() + readyAboveTolerance;
        boolean timedOut = wantShot && canForce && now - waitingSince >= readyTimeoutSeconds;
        if (wantShot && fireAllowed && (ready || timedOut)) {
            startFeed(!ready || encoderFault);
            return;
        }

        if (ready) {
            setState(State.READY);
        } else if (activeShot != null && !activeShot.complete) {
            setState(State.RECOVERING);
        } else {
            setState(State.SPINNING_UP);
        }
    }

    private void startFeed(boolean forced) {
        counterWaitSince = -1.0;
        if (activeShot != null && !activeShot.complete) {
            activeShot.complete = true;
        }
        double shotTarget = shotTargetVelocity();
        activeShot = new Shot(shotsAttempted + 1, now, shotTarget, measured, voltage, forced);
        activeShot.burstBoost = shotTarget - targetVelocity;
        activeShot.preCounterVelocity = counterMeasured;
        activeShot.counterTarget = counterTarget;
        if (counterGateSkipped) {
            activeShot.mark = "CW SLOW";
        }
        activeShot.mode = controlMode;
        activeShot.recoveryBoost = recoveryBoost;
        activeShot.kS = kS;
        activeShot.kV = kV;
        activeShot.kP = kP;
        activeShot.kI = kI;
        activeShot.feedSetpointBoost = feedSetpointBoost;
        activeShot.readyTolerance = readyTolerance;
        activeShot.shotDetectDrop = shotDetectDrop;
        activeShot.feedMaxSeconds = feedMaxSeconds;
        activeShot.feedTransferPower = feedTransferPower;
        activeShot.pendingStagingPower = pendingStagingPower;
        history.add(activeShot);
        if (history.size() > SHOT_HISTORY) {
            history.remove(0);
        }
        if (queuedShots > 0) {
            queuedShots--;
            burstFired++;
            activeShot.burstIndex = burstFired;
            activeShot.burstSize = burstSize;
            if (streamBurst && queuedShots > 0 && activeShot.burstIndex == 1) {
                activeShot.streamBalls = queuedShots + 1;
                burstFired += queuedShots;
                queuedShots = 0;
            }
        }
        queuedAt = now;
        waitingSince = -1.0;
        detectCount = 0;
        sequenceShots++;
        lastWantAt = now;
        setState(State.FEEDING);
    }

    private void finishFeed(boolean detected) {
        Shot shot = activeShot;
        shot.feedSeconds = now - shot.startTime;
        shot.endTime = now;
        int balls = Math.max(1, shot.streamBalls);
        shotsAttempted += balls;
        if (detected) {
            shotsDetected += balls;
        }
        if (encoderFault) {
            faultReadyAt = now + FAULT_RECOVERY_SECONDS;
        }
        setState(State.CLOSING);
        if (!detected && encoderFault) {
            shot.complete = true;
        }
    }

    private void setState(State next) {
        if (state != next) {
            state = next;
            stateSince = now;
        }
    }

    public void setBlockerControlEnabled(boolean enabled) {
        blockerControl = enabled;
    }

    private void writeMechanism() {
        boolean open = state == State.FEEDING || state == State.MANUAL_OPEN;
        if (blockerControl) {
            writeBlocker(open ? Constants.BLOCKER_OPEN_POSITION : Constants.BLOCKER_CLOSED_POSITION);
        }

        double transferPower;
        if (state == State.FEEDING) {
            transferPower = feedTransferPower;
        } else if (state == State.CLOSING) {
            transferPower = closingTransferPower;
        } else {
            transferPower = stagingTransferPower;
            boolean shotPending = queuedShots > 0 || firingHeld;
            if (shotPending && state != State.MANUAL_OPEN && state != State.OFF && stagingTransferPower >= 0.0) {
                transferPower = Math.max(transferPower, pendingStagingPower);
            }
        }
        writeTransfer(transferPower);
    }

    private void writeFlywheel(double dt) {
        double boost = 0.0;
        if (state == State.FEEDING && feedSetpointBoost != 0.0) {
            double ramp = feedSetpointBoostRampSeconds <= 0 ? 1.0
                    : Range.clip((now - activeShot.startTime) / feedSetpointBoostRampSeconds, 0.0, 1.0);
            boost = feedSetpointBoost * ramp;
        }
        commandedVelocity = enabled ? Range.clip(shotTargetVelocity() + boost, MIN_TARGET_VELOCITY, MAX_TARGET_VELOCITY) : 0.0;

        if (openLoopPower != null) {
            commandedVelocity = 0.0;
            power = Range.clip(openLoopPower, 0.0, 1.0);
            if (controlMode == ControlMode.HUB_PIDF) {
                setControlMode(ControlMode.CUSTOM);
            }
            writePower(power);
            return;
        }

        if ((encoderFault || encoderReversed) && controlMode == ControlMode.HUB_PIDF) {
            setControlMode(ControlMode.CUSTOM);
        }

        if (encoderReversed) {
            integral = 0.0;
            boosting = false;
            power = 0.0;
            writePower(0.0);
            return;
        }

        if (controlMode == ControlMode.HUB_PIDF) {
            power = 0.0;
            writeVelocity(commandedVelocity);
            return;
        }

        if (commandedVelocity <= 0.0) {
            integral = 0.0;
            boosting = false;
            power = 0.0;
            writePower(0.0);
            return;
        }

        double error = commandedVelocity - measured;
        double feedforward = (kS + kV * commandedVelocity) * NOMINAL_VOLTAGE / voltage;

        if (encoderFault) {
            integral = 0.0;
            boosting = false;
            power = Range.clip(feedforward, 0.0, 1.0);
            writePower(power);
            return;
        }

        if (!shotDisturbed() && Math.abs(error) <= INTEGRAL_ZONE) {
            integral = Range.clip(integral + kI * error * dt, -INTEGRAL_LIMIT, INTEGRAL_LIMIT);
        }

        double boostError = Math.min(error, commandedVelocity - filteredVelocity);
        if (recoveryBoost) {
            if (boostError > recoveryBoostEnter) {
                boosting = true;
            } else if (error < recoveryBoostExit) {
                boosting = false;
            }
        } else {
            boosting = false;
        }

        if (filteredVelocity - commandedVelocity > BRAKE_ERROR) {
            integral = Math.min(integral, 0.0);
            boosting = false;
            power = -BRAKE_POWER;
        } else {
            power = boosting ? 1.0 : Range.clip(feedforward + kP * error + integral, 0.0, 1.0);
        }
        writePower(power);
    }

    private boolean shotDisturbed() {
        return state == State.FEEDING || state == State.CLOSING || state == State.RECOVERING;
    }

    private void updateEncoderFault() {
        boolean driving = controlMode == ControlMode.CUSTOM ? power >= ENCODER_FAULT_POWER : commandedVelocity > 0.0;
        if (driving && measured <= -ENCODER_FAULT_VELOCITY) {
            if (reversedSince < 0) {
                reversedSince = now;
            } else if (now - reversedSince >= ENCODER_REVERSED_SECONDS) {
                encoderReversed = true;
            }
        } else {
            reversedSince = -1.0;
        }
        if (driving && Math.abs(measured) < ENCODER_FAULT_VELOCITY) {
            if (faultSince < 0) {
                faultSince = now;
            } else if (now - faultSince >= ENCODER_FAULT_SECONDS && !encoderFault) {
                encoderFault = true;
                faultReadyAt = now + FAULT_SPINUP_SECONDS;
            }
        } else {
            faultSince = -1.0;
            if (Math.abs(measured) >= ENCODER_FAULT_VELOCITY) {
                encoderFault = false;
            }
        }
    }

    private void readVoltage() {
        if (voltageSensor != null) {
            double reading = voltageSensor.getVoltage();
            if (reading > MIN_VALID_VOLTAGE) {
                voltage = lastVoltageRead < 0 ? reading : voltage + VOLTAGE_FILTER * (reading - voltage);
            }
        }
        lastVoltageRead = now;
    }

    private boolean stale(double value, double last, double writtenAt) {
        return value != last || writtenAt < 0 || now - writtenAt >= REWRITE_SECONDS;
    }

    private void writePower(double value) {
        if (stale(value, lastPowerWritten, powerWrittenAt)) {
            outtake.setPower(value);
            lastPowerWritten = value;
            powerWrittenAt = now;
        }
    }

    private void writeVelocity(double value) {
        if (stale(value, lastVelocityWritten, velocityWrittenAt)) {
            outtake.setVelocity(value);
            lastVelocityWritten = value;
            velocityWrittenAt = now;
        }
    }

    private void writeBlocker(double position) {
        if (stale(position, lastBlockerWritten, blockerWrittenAt)) {
            blocker.setPosition(position);
            lastBlockerWritten = position;
            blockerWrittenAt = now;
        }
    }

    private void writeTransfer(double value) {
        if (stale(value, lastTransferWritten, transferWrittenAt)) {
            transfer.setPower(value);
            lastTransferWritten = value;
            transferWrittenAt = now;
        }
    }

    public void shutdown() {
        stop();
        openLoopPower = null;
        outtake.setPower(0.0);
        if (controlMode == ControlMode.HUB_PIDF) {
            outtake.setVelocity(0.0);
        }
        transfer.setPower(0.0);
        if (counterWheel != null) {
            if (counterCustomActive) {
                counterWheel.setPower(0.0);
            } else {
                counterWheel.setVelocity(0.0);
            }
            counterTarget = 0.0;
            counterPower = 0.0;
            counterIntegral = 0.0;
            lastCounterWritten = 0.0;
            counterWrittenAt = now;
        }
        blocker.setPosition(Constants.BLOCKER_CLOSED_POSITION);
        lastBlockerWritten = Constants.BLOCKER_CLOSED_POSITION;
        blockerWrittenAt = now;
        lastPowerWritten = 0.0;
        lastVelocityWritten = 0.0;
        lastTransferWritten = 0.0;
        powerWrittenAt = now;
        velocityWrittenAt = now;
        transferWrittenAt = now;
    }

    public State state() {
        return state;
    }

    public boolean isReady() {
        return ready;
    }

    public boolean isFeeding() {
        return state == State.FEEDING;
    }

    public boolean isBusy() {
        return state == State.FEEDING || state == State.CLOSING;
    }

    public boolean encoderFault() {
        return encoderFault;
    }

    public boolean encoderReversed() {
        return encoderReversed;
    }

    public boolean canFire() {
        return enabled && !encoderReversed && targetVelocity >= MIN_FIRE_VELOCITY;
    }

    public double measuredVelocity() {
        return measured;
    }

    public double filteredVelocity() {
        return filteredVelocity;
    }

    public boolean hasCounterWheel() {
        return counterWheel != null;
    }

    public double counterVelocity() {
        return counterMeasured;
    }

    public double counterTargetVelocity() {
        return counterTarget;
    }

    public boolean counterReady() {
        return counterReady;
    }

    public boolean counterFault() {
        return counterFault;
    }

    public double commandedVelocity() {
        return commandedVelocity;
    }

    public double power() {
        return power;
    }

    public double batteryVoltage() {
        return voltage;
    }

    public double spinUpSeconds() {
        return spinUpSeconds;
    }

    public double time() {
        return now;
    }

    public int queuedShots() {
        return queuedShots;
    }

    public int shotsAttempted() {
        return shotsAttempted;
    }

    public int shotsDetected() {
        return shotsDetected;
    }

    public Shot activeShot() {
        return activeShot;
    }

    public Shot lastShot() {
        return history.isEmpty() ? null : history.get(history.size() - 1);
    }

    public List<Shot> history() {
        return history;
    }

    public void clearHistory() {
        history.clear();
    }

    public String waitingOn() {
        if (!enabled) {
            return "launcher is OFF";
        }
        if (encoderReversed) {
            return "outtake encoder reads backwards";
        }
        if (targetVelocity < MIN_FIRE_VELOCITY) {
            return "target velocity too low";
        }
        if (state == State.FEEDING || state == State.CLOSING) {
            return "firing";
        }
        if (!fireAllowed) {
            return "fire blocked (not aligned / goal facing down)";
        }
        if (encoderFault) {
            return String.format("encoder fault - timed recovery %.1f s", Math.max(0.0, faultReadyAt - now));
        }
        if (!inWindowNow) {
            return String.format("flywheel %+.0f from target (needs -%.0f to +%.0f)", filteredVelocity - shotTargetVelocity(), readyTolerance, readyAboveTolerance);
        }
        if (!mainReadyNow) {
            return "flywheel settling";
        }
        if (!counterReady && !counterGateSkipped) {
            double left = counterWaitSince < 0 ? COUNTER_READY_MAX_WAIT_SECONDS
                    : COUNTER_READY_MAX_WAIT_SECONDS - (now - counterWaitSince);
            return String.format("counter wheel %+.0f from target - fires anyway in %.1f s", counterMeasured - counterTarget, Math.max(0.0, left));
        }
        return ready ? "ready" : "waiting";
    }

    public String statusText() {
        if (encoderReversed) {
            return "ENCODER REVERSED - MOTOR STOPPED";
        }
        if (enabled && targetVelocity < MIN_FIRE_VELOCITY) {
            return "TARGET TOO LOW TO FIRE";
        }
        if (encoderFault) {
            return "ENCODER FAULT";
        }
        switch (state) {
            case OFF:
                return "OFF";
            case SPINNING_UP:
                return "SPINNING UP - WAIT";
            case READY:
                return "READY TO FIRE";
            case FEEDING:
                return "FIRING";
            case CLOSING:
                return "CLOSING BLOCKER";
            case RECOVERING:
                return "RECOVERING - WAIT";
            case MANUAL_OPEN:
                return "BLOCKER MANUALLY OPEN";
            default:
                return state.toString();
        }
    }

    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Launcher", statusText());
        telemetry.addData("Velocity", "target %.0f  measured %.0f  error %+.0f%s",
                commandedVelocity, measured, commandedVelocity - measured,
                burstBoostActive() ? String.format("  (burst +%.0f)", shotTargetVelocity() - targetVelocity) : "");
        if (counterWheel == null) {
            telemetry.addData("Counter wheel", "NOT IN CONFIG - add a motor named \"%s\"", Constants.COUNTER_WHEEL);
        } else {
            telemetry.addData("Counter wheel", "target %.0f  measured %.0f  (%.2fx outtake)  %s%s%s",
                    counterTarget, counterMeasured, counterWheelRatio,
                    counterCustomActive ? String.format("power %.2f%s", counterPower, counterBoosting ? " BOOST" : "") : "hub PID",
                    counterReady ? "  at speed" : "  NOT at speed",
                    counterFault ? "  !! ENCODER FAULT - open loop" : "");
        }
        if (controlMode == ControlMode.CUSTOM) {
            telemetry.addData("Motor", "power %.2f%s  battery %.1f V",
                    power, boosting ? "  RECOVERY BOOST" : "", voltage);
        } else {
            telemetry.addData("Motor", "hub PIDF  battery %.1f V", voltage);
        }
        if ((queuedShots > 0 || firingHeld) && !ready) {
            telemetry.addData("Waiting on", waitingOn());
        }
        if (sequenceTrim) {
            telemetry.addData("Ball trim", "next ball #%d  %+.0f ticks  (ball 1 %+.0f, ball 2 %+.0f, then 0)",
                    sequenceShots + 1, ballTrim(), FIRST_BALL_TRIM, SECOND_BALL_TRIM);
        }
        telemetry.addData("Shots", "fired %d  queued %d%s%s",
                shotsAttempted, queuedShots, firingHeld ? "  (holding fire)" : "",
                queuedShots > 0 && burstSize > 1 ? String.format("  burst %d / %d", burstFired, burstSize) : "");
        Shot last = lastShot();
        if (last != null) {
            telemetry.addData("Last shot", last.summary());
        }
        if (encoderFault) {
            telemetry.addLine("!! outtake encoder reads ~0 while powered - running open loop, check the encoder cable");
        }
        if (encoderReversed) {
            telemetry.addLine("!! outtake velocity is NEGATIVE while powered forward - encoder on the wrong port or OUTTAKE_DIRECTION wrong");
        }
    }
}
