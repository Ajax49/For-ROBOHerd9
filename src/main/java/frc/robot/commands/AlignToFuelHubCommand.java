package frc.robot.commands;

import java.util.function.Consumer;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;

import frc.robot.Constants;
import frc.robot.FieldGeometry;
import frc.robot.HubTagVision;
import frc.robot.LimelightHelpers;
import frc.robot.subsystems.CommandSwerveDrivetrain;

public class AlignToFuelHubCommand extends Command {

    private static final double TX_TOLERANCE_DEG = 1.0;
    private static final int REQUIRED_STABLE_CYCLES = 5;
    private static final double MAX_ROT_RAD_PER_SEC = 5.0;
    private static final double DIRECT_AIM_LATCH_SEC = 0.10;
    private static final String FRONT_LIMELIGHT = Constants.Vision.Front.LIMELIGHT_NAME;

    private final CommandSwerveDrivetrain drivetrain;
    private final Consumer<Boolean> hubTagStatusConsumer;
    private final Runnable clearLedAction;
    private final PIDController txPid = new PIDController(0.06, 0.0, 0.001);

    private final SwerveRequest.FieldCentric holdAndTurnRequest =
        new SwerveRequest.FieldCentric()
            .withDriveRequestType(DriveRequestType.OpenLoopVoltage);

    private int stableCycles = 0;
    private int[] hubTagIds = new int[0];
    private double lastGoodDirectCenterErrorDeg = Double.NaN;
    private double lastGoodDirectCenterTimestampSec = Double.NEGATIVE_INFINITY;
    private double lastGoodDirectDistanceMeters = Double.NaN;

    public AlignToFuelHubCommand(CommandSwerveDrivetrain drivetrain) {
        this(drivetrain, ignored -> {}, () -> {});
    }

    public AlignToFuelHubCommand(
        CommandSwerveDrivetrain drivetrain,
        Consumer<Boolean> hubTagStatusConsumer,
        Runnable clearLedAction
    ) {
        this.drivetrain = drivetrain;
        this.hubTagStatusConsumer = hubTagStatusConsumer;
        this.clearLedAction = clearLedAction;
        addRequirements(drivetrain);
    }

    @Override
    public void initialize() {
        stableCycles = 0;

        txPid.reset();

        hubTagIds = FieldGeometry.getAllFuelHubTagIds();
        lastGoodDirectCenterErrorDeg = Double.NaN;
        lastGoodDirectCenterTimestampSec = Double.NEGATIVE_INFINITY;
        lastGoodDirectDistanceMeters = Double.NaN;
        LimelightHelpers.SetFiducialIDFiltersOverride(FRONT_LIMELIGHT, hubTagIds);

        SmartDashboard.putString("AutoShoot/State", "Aligning");
        SmartDashboard.putString("AutoShoot/AlignSource", "Initializing");
    }

    @Override
    public void execute() {
        double nowSec = Timer.getFPGATimestamp();
        double omega;
        HubTagVision.HubCenterEstimate directEstimate =
            HubTagVision.estimatePreferredFuelHubCenterRobotSpace(FRONT_LIMELIGHT, drivetrain.getPose());
        boolean usingLatchedDirectAim = false;
        double centerErrorDeg = Double.NaN;
        double distanceMeters = directEstimate.distanceMeters();
        String alignSource = "NoLimelightHubCenter";
        hubTagStatusConsumer.accept(directEstimate.isValid());

        if (directEstimate.isValid()) {
            centerErrorDeg = directEstimate.centerErrorDeg();
            distanceMeters = directEstimate.distanceMeters();
            lastGoodDirectCenterErrorDeg = centerErrorDeg;
            lastGoodDirectCenterTimestampSec = nowSec;
            lastGoodDirectDistanceMeters = distanceMeters;
            omega = MathUtil.clamp(
                txPid.calculate(centerErrorDeg, 0.0),
                -MAX_ROT_RAD_PER_SEC,
                MAX_ROT_RAD_PER_SEC
            );
            alignSource = directEstimate.visibleHubTagCount() >= 2
                ? "LimelightHubCenterRobotSpaceMultiTag"
                : "LimelightHubCenterRobotSpaceSingleTag";

            if (Math.abs(centerErrorDeg) <= TX_TOLERANCE_DEG) {
                stableCycles++;
            } else {
                stableCycles = 0;
            }
        } else if (Double.isFinite(lastGoodDirectCenterErrorDeg)
                && (nowSec - lastGoodDirectCenterTimestampSec) <= DIRECT_AIM_LATCH_SEC) {
            usingLatchedDirectAim = true;
            centerErrorDeg = lastGoodDirectCenterErrorDeg;
            distanceMeters = lastGoodDirectDistanceMeters;
            omega = MathUtil.clamp(
                txPid.calculate(lastGoodDirectCenterErrorDeg, 0.0),
                -MAX_ROT_RAD_PER_SEC,
                MAX_ROT_RAD_PER_SEC
            );
            alignSource = "LimelightHubCenterRobotSpaceLatched";

            if (Math.abs(lastGoodDirectCenterErrorDeg) <= TX_TOLERANCE_DEG) {
                stableCycles++;
            } else {
                stableCycles = 0;
            }
        } else {
            omega = 0.0;
            stableCycles = 0;
        }

        drivetrain.setControl(
            holdAndTurnRequest
                .withVelocityX(0.0)
                .withVelocityY(0.0)
                .withRotationalRate(omega)
        );

        SmartDashboard.putString("AutoShoot/AlignSource", alignSource);
        SmartDashboard.putNumber("AutoShoot/AlignTxDeg", centerErrorDeg);
        SmartDashboard.putNumber("AutoShoot/AlignErrorDeg", centerErrorDeg);
        SmartDashboard.putNumber("AutoShoot/AlignDistanceMeters", distanceMeters);
        SmartDashboard.putNumber("AutoShoot/AlignDirectVisibleTagCount", directEstimate.visibleHubTagCount());
        SmartDashboard.putBoolean("AutoShoot/AlignDirectLatched", usingLatchedDirectAim);
    }

    @Override
    public void end(boolean interrupted) {
        drivetrain.stop();
        clearLedAction.run();
        LimelightHelpers.SetFiducialIDFiltersOverride(FRONT_LIMELIGHT, new int[0]);
        SmartDashboard.putString("AutoShoot/State", "Idle");
        SmartDashboard.putString("AutoShoot/AlignSource", interrupted ? "Interrupted" : "Idle");
        SmartDashboard.putNumber("AutoShoot/AlignTxDeg", Double.NaN);
        SmartDashboard.putNumber("AutoShoot/AlignErrorDeg", Double.NaN);
        SmartDashboard.putNumber("AutoShoot/AlignDistanceMeters", Double.NaN);
        SmartDashboard.putNumber("AutoShoot/AlignDirectVisibleTagCount", 0);
        SmartDashboard.putBoolean("AutoShoot/AlignDirectLatched", false);
    }

    @Override
    public boolean isFinished() {
        return stableCycles >= REQUIRED_STABLE_CYCLES;
    }
}
