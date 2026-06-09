// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

/** Add your docs here. */
public class constants {

    private constants() {
    } // impede instanciação

    // **** LED ****/
    public static final int LED_PWM = 9;

    // **** BASE SWERVE ****/
    public static final class baseSwerve {
        // Kraken drive/steer
        public static final int KRAKEN_1_ID = 1;
        public static final int KRAKEN_2_ID = 2;
        public static final int KRAKEN_3_ID = 3;
        public static final int KRAKEN_4_ID = 4;
        public static final int KRAKEN_5_ID = 5;
        public static final int KRAKEN_6_ID = 6;
        public static final int KRAKEN_7_ID = 7;
        public static final int KRAKEN_8_ID = 8;

        // Sensors
        public static final int PIGEON_ID = 20;

        public static final int CANCODER_FL_ID = 21;
        public static final int CANCODER_FR_ID = 22;
        public static final int CANCODER_BL_ID = 23;
        public static final int CANCODER_BR_ID = 24;
    }

    // **** INDEXER ****/
    public static final class indexer {
        public static final int KRAKEN_ID = 14;
    }

    // **** INTAKE ****/
    public static final class intake {
        public static final int LEFT_VORTEX_ID = 17;
        public static final int RIGHT_VORTEX_ID = 18;
    }

    // **** INTAKE EXTENSION ****/
    public static final class intakeExtension {
        public static final int KRAKEN_ID = 16;
        public static final int MAGNET_EXTENDED_DIO = 7;
        public static final int MAGNET_RETRACTED_DIO = 9;
    }

    // **** SHOOTER ****/
    public static final class shooter {
        public static final int NEO_ID = 19;
    }

    // **** SHOOTER HOOD ****/
    public static final class shooterHood {
        public static final int NEO_550_LEFT_ID = 25;
        public static final int NEO_550_RIGHT_ID = 26;

        public static final int THROUGHBORE_PWM = 0;
    }

    // **** TURRET ****/
    public static final class turret {
        public static final int KRAKEN_ID = 27;

        public static final int MAGNET_0_DEGREE_DIO = 3;
        public static final int MAGNET_355_DEGREE_DIO = 4;
    }

    // **** FEEDER ****/
    public static final class feeder {
        public static final int KRAKEN_ID = 15;
    }

}
