// File: src/main/java/frc/robot/RobotContainer.java
package frc.robot;

import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.Newton;
import static edu.wpi.first.units.Units.RadiansPerSecond;
import static edu.wpi.first.units.Units.RotationsPerSecond;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.ParallelCommandGroup;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.RobotModeTriggers;

import com.pathplanner.lib.auto.NamedCommands;
import com.pathplanner.lib.commands.PathPlannerAuto;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;

import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.CommandSwerveDrivetrain;
import frc.robot.Telemetry;
import frc.robot.Vision.VisionFusion;
import frc.robot.commands.AutoCommands.AutoDesceIntakeExtension;
import frc.robot.commands.AutoCommands.AutoIntake;
import frc.robot.commands.AutoCommands.SetShooterPowerToHub;
import frc.robot.commands.AutoCommands.SetTurretAimToHub;
import frc.robot.commands.Turret.AimTurretToHub;
import frc.robot.commands.Turret.resetTurretEncoder;
import frc.robot.commands.Turret.turretRotationManual;
import frc.robot.commands.Turret.turretSetAngleCommand;
import frc.robot.commands.ShooterHood.shooterHoodManual;
import frc.robot.commands.Indexer.indexerManual;
import frc.robot.commands.IntakeExtension.intakeExtensionManual;
import frc.robot.commands.Feeder.feederManual;
import frc.robot.commands.Shooter.AutoShooterPowerToHub;
import frc.robot.commands.Shooter.SetShooterRPMFromHubDistance;
import frc.robot.commands.Shooter.shooterManual;
import frc.robot.commands.Shooter.shooterSetRPM;
import frc.robot.commands.Intake.intakeManual;
import frc.robot.subsystems.turretSubsystem;
import frc.robot.subsystems.shooterSubsystem;
import frc.robot.subsystems.shooterSubsystemUP;
//import frc.robot.subsystems.shooterHoodSubsystem;
import frc.robot.subsystems.indexerSubsystem;
import frc.robot.subsystems.feederSubsystem;
import frc.robot.subsystems.intakeExtensionSubsystem;
import frc.robot.subsystems.intakeSubsystem;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

import frc.robot.subsystems.ledSubsystem;
import frc.robot.subsystems.ledSubsystem.LedMode;
import frc.robot.constants;

public class RobotContainer {
        private final double maxSpeed = 1.0 * TunerConstants.kSpeedAt12Volts.in(MetersPerSecond);
        private final double maxAngularRate = RotationsPerSecond.of(1.0).in(RadiansPerSecond);

        private final SwerveRequest.FieldCentric drive = new SwerveRequest.FieldCentric()
                        .withDeadband(maxSpeed * 0.1)
                        .withRotationalDeadband(maxAngularRate * 0.1)
                        .withDriveRequestType(DriveRequestType.OpenLoopVoltage);
                       //.withDriveRequestType(DriveRequestType.Velocity);//test

        public final CommandSwerveDrivetrain drivetrain = TunerConstants.createDrivetrain();

        private final Telemetry logger = new Telemetry(maxSpeed);

        @SuppressWarnings("unused")
        private final VisionFusion vision = new VisionFusion(drivetrain);

        private final CommandXboxController joyDriver1 = new CommandXboxController(0);
        private final CommandXboxController joyDriver2 = new CommandXboxController(1);
        private final CommandXboxController joyTest1 = new CommandXboxController(2);
        private final CommandXboxController joyTest2 = new CommandXboxController(3);

        private final turretSubsystem turret = new turretSubsystem();
        private final shooterSubsystem shooter = new shooterSubsystem();
        // private final shooterHoodSubsystem hood = new shooterHoodSubsystem();
        private final indexerSubsystem indexer = new indexerSubsystem();
        private final feederSubsystem feeder = new feederSubsystem();
        private final intakeExtensionSubsystem intakeExtension = new intakeExtensionSubsystem();
        private final intakeSubsystem intake = new intakeSubsystem();

        private final ledSubsystem leds = new ledSubsystem(9, 60);

        private boolean driver2Enabled = false;
        private final SendableChooser<Command> autoChooser = new SendableChooser<>();
        private String selectedAutoName = "Nenhum";

        public RobotContainer() {
                // This is what makes NT:/DriveState/Pose update in AdvantageScope.
                drivetrain.registerTelemetry(logger::telemeterize);

                registerAutoCommands();
                configureAutoChooser();
                SmartDashboard.putString("Auto/Selecionado", selectedAutoName);
                configureBindings();
                leds.setMode(LedMode.RAINBOW);

                SmartDashboard.putBoolean("OI/Driver2Enabled", driver2Enabled);
        }

        private void configureBindings() {
                drivetrain.setDefaultCommand(
                                drivetrain.applyRequest(() -> drive
                                                .withVelocityX(-joyDriver1.getLeftY() * maxSpeed)
                                                .withVelocityY(-joyDriver1.getLeftX() * maxSpeed)
                                                .withRotationalRate(-joyDriver1.getRightX() * maxAngularRate)));

                final var idle = new SwerveRequest.Idle();
                RobotModeTriggers.disabled().whileTrue(
                                drivetrain.applyRequest(() -> idle).ignoringDisable(true));

                joyDriver1Commands();
                joyDriver2Commands();
                // joyTest1Commands();
                // joyTest2Commands();
        }

        private void joyDriver1Commands() {
                // joyDriver1.back().and((joyDriver1.y().negate()))
                // .onTrue(drivetrain.runOnce(drivetrain::seedFieldCentric));

                // DO NOT register telemetry here anymore.
                // drivetrain.registerTelemetry(logger::telemeterize);

                joyDriver1.leftTrigger().whileTrue(new ParallelCommandGroup(
                                new feederManual(feeder, -1),
                                new indexerManual(indexer, 0.9)));

                joyDriver1.rightTrigger().whileTrue(new ParallelCommandGroup(
                                new SetShooterRPMFromHubDistance(shooter, drivetrain),
                                new AimTurretToHub(turret, drivetrain)));

                joyDriver1.a().whileTrue(new ParallelCommandGroup(
                                new shooterSetRPM(shooter, 5000),
                                new AimTurretToHub(turret, drivetrain)));

                joyDriver1.b().whileTrue(new shooterSetRPM(shooter, 5000));

                joyDriver1.leftBumper().onTrue(new intakeManual(intake, -0.7));
                joyDriver1.rightBumper().onTrue(new intakeManual(intake, 0.0));

                joyDriver1.y().whileTrue(new turretSetAngleCommand(turret, 0));
                // joyDriver1.x().whileTrue(new turretSetAngleCommand(turret, -90.0));
                // joyDriver1.b().whileTrue(new turretSetAngleCommand(turret, 90.0));

                // joyDriver1.b().whileTrue(new shooterManual(shooter, 0.9));
                // joyDriver1.b().whileTrue(new shooterSetRPM(shooter, 1500));
                // joyDriver1.b().whileTrue(new SetShooterRPMFromHubDistance(shooter,
                // drivetrain));

                joyDriver1.povRight().whileTrue(new turretRotationManual(turret, 0.2));
                joyDriver1.povLeft().whileTrue(new turretRotationManual(turret, -0.2));

                // joyDriver1.a().onTrue(new AimTurretToHub(turret, drivetrain));
                // joyDriver1.start().onTrue(new resetTurretEncoder(turret));

                joyDriver1.povUp().whileTrue(new intakeExtensionManual(intakeExtension, 0.18));
                joyDriver1.povDown().whileTrue(new intakeExtensionManual(intakeExtension, -0.18));

                // TESTE***TESTE**TESTE
                // joyDriver1.start().whileTrue(new SetShooterRPMFromHubDistance(shooter,
                // drivetrain));

                /*
                 * joyDriver1.start().onTrue(
                 * Commands.runOnce(() -> {
                 * driver2Enabled = true;
                 * SmartDashboard.putBoolean("OI/Driver2Enabled", true);
                 * }));
                 * 
                 * joyDriver1.start().onFalse(
                 * Commands.runOnce(() -> {
                 * driver2Enabled = false;
                 * SmartDashboard.putBoolean("OI/Driver2Enabled", false);
                 * }));
                 */

                joyDriver1.start().whileTrue(


                        
                                new AimTurretToHub(turret, drivetrain));
        }

        private void joyDriver2Commands() {

                // REVERSE INTAKE ***A***
                joyDriver2.a().whileTrue(new intakeManual(intake, 0.65));

                // INTAKE EXTENSION - UP/DOWN
                joyDriver2.povUp().whileTrue(new intakeExtensionManual(intakeExtension, 0.22));
                joyDriver2.povDown().whileTrue(new intakeExtensionManual(intakeExtension, -0.15));

                // REVERSE SHOOTER ***B***
                joyDriver2.b().whileTrue(new shooterManual(shooter, -0.9));

                // REVERSE FEEDER + INDEXER ***X***
                joyDriver2.x().whileTrue(new ParallelCommandGroup(
                                new feederManual(feeder, 0.8),
                                new indexerManual(indexer, -0.4)));

                joyDriver2.povDown().whileTrue(new intakeExtensionManual(intakeExtension, -0.50));
        }

        private void joyTest1Commands() {
                joyTest1.x().whileTrue(new turretSetAngleCommand(turret, 90));
                joyTest1.y().whileTrue(new turretSetAngleCommand(turret, 0));
                joyTest1.b().whileTrue(new turretSetAngleCommand(turret, -90));

                joyTest1.povRight().whileTrue(new turretRotationManual(turret, 0.50));
                joyTest1.povLeft().whileTrue(new turretRotationManual(turret, -0.50));

                joyTest1.a().onTrue(new AimTurretToHub(turret, drivetrain));
                joyTest1.start().onTrue(new resetTurretEncoder(turret));
        }

        private void joyTest2Commands() {

        }

        public Command getAutonomousCommand() {
                // return new PathPlannerAuto("EsquerdaCatch");
                // return new PathPlannerAuto("MeioRetoSemClimber");
                return new PathPlannerAuto("DireitaLombadaShoot");

                // 'return autoChooser.getSelected();
        }

        /*
         * public Command getAutonomousCommand() { //ALTERADO
         * Command selected = autoChooser.getSelected();
         * 
         * selectedAutoName = autoChooser.getSelected().getName();
         * SmartDashboard.putString("Auto/Selecionado", selectedAutoName);
         * 
         * return selected;
         * }
         */

        public void registerAutoCommands() {
                NamedCommands.registerCommand("ShootBall", new shooterManual(shooter, 0.8));
                NamedCommands.registerCommand("IndexerOn", new indexerManual(indexer, 0.4));
                NamedCommands.registerCommand("FeederOn", new feederManual(feeder, -0.8));

                NamedCommands.registerCommand("TurretTo180", new turretSetAngleCommand(turret, 180));
                NamedCommands.registerCommand("TurretTo135", new turretSetAngleCommand(turret, 135));
                NamedCommands.registerCommand("TurretTo225", new turretSetAngleCommand(turret, 225));

                // ***Comandos instantênos***
                NamedCommands.registerCommand(// MIRA TURRETA NO HUB
                                "AimTurret",
                                new SetTurretAimToHub(turret, drivetrain));

                NamedCommands.registerCommand(
                                "DesceIntake",
                                Commands.sequence(
                                                new AutoDesceIntakeExtension(intakeExtension, -0.15),
                                                Commands.waitSeconds(0.4),
                                                new AutoDesceIntakeExtension(intakeExtension, 0.0)));
                NamedCommands.registerCommand(
                                "SobeIntake",
                                Commands.sequence(
                                                new AutoDesceIntakeExtension(intakeExtension, 0.15),
                                                Commands.waitSeconds(1.2),
                                                new AutoDesceIntakeExtension(intakeExtension, 0.0)));

                NamedCommands.registerCommand("LigaIntake", new AutoIntake(intake, 0.6));
                NamedCommands.registerCommand("DesligaIntake", new AutoIntake(intake, 0.0));

                // ***Comandos sequenciais***
                NamedCommands.registerCommand(
                                "AutoShoot",
                                Commands.sequence(
                                                new SetShooterPowerToHub(shooter, drivetrain),
                                                Commands.waitSeconds(2.0),
                                                Commands.runOnce(() -> feeder.setManual(-0.8)),
                                                Commands.runOnce(() -> indexer.setManual(0.4), indexer),
                                                Commands.waitSeconds(4.0),
                                                Commands.runOnce(() -> feeder.stopFeeder(), feeder),
                                                Commands.runOnce(() -> indexer.stopIndexer(), indexer),
                                                Commands.runOnce(() -> shooter.stopShooter(), shooter)));

                NamedCommands.registerCommand("AutoAimShootHub",
                                Commands.parallel(
                                                new AimTurretToHub(turret, drivetrain),
                                                Commands.sequence(
                                                                new SetShooterPowerToHub(shooter, drivetrain),
                                                                Commands.waitSeconds(3.0),
                                                                Commands.runOnce(() -> feeder.setManual(-0.8)),
                                                                Commands.runOnce(() -> indexer.setManual(0.4), indexer),
                                                                Commands.waitSeconds(5.0),
                                                                Commands.runOnce(() -> feeder.stopFeeder(), feeder),
                                                                Commands.runOnce(() -> indexer.stopIndexer(), indexer),
                                                                Commands.runOnce(() -> shooter.stopShooter(),
                                                                                shooter))));

        }

        private void configureAutoChooser() {
                autoChooser.setDefaultOption("MeioRetoSemClimber",
                                new PathPlannerAuto("MeioRetoSemClimber"));

                autoChooser.addOption("DireitaLombadaShoot",
                                new PathPlannerAuto("DireitaLombadaShoot"));

                autoChooser.addOption("EsquerdaCurtaSemCatch",
                                new PathPlannerAuto("EsquerdaCurtaSemCatch"));

                autoChooser.addOption("EsquerdaSemCatch",
                                new PathPlannerAuto("EsquerdaSemCatch"));

                autoChooser.addOption("DoNothing",
                                Commands.none());

                SmartDashboard.putData("Auto Selector", autoChooser);
        }
}