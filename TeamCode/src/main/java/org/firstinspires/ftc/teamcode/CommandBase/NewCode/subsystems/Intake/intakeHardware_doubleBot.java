package org.firstinspires.ftc.teamcode.CommandBase.NewCode.subsystems.Intake;

import androidx.annotation.NonNull;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.CommandBase.NewCode.subsystems.Drive.Drivebase.DriveBase;
import org.firstinspires.ftc.teamcode.CommandBase.OpModeEX;

import dev.weaponboy.nexus_command_base.Hardware.MotorEx;
import dev.weaponboy.nexus_command_base.Hardware.ServoDegrees;
import dev.weaponboy.nexus_command_base.Subsystem.SubSystem;

  import org.firstinspires.ftc.teamcode.CommandBase.LoopProfiler;

  @Config
  public class intakeHardware_doubleBot extends SubSystem {

      /** Flower servo positions in degrees (FServo, range 255). Adjustable live in the Dashboard. */
      public static double FLOWER_DOWN_DEG = 0;
      public static double FLOWER_UP_DEG = 140;
      /** Jiggle at the down position: +/- this many degrees around FLOWER_DOWN_DEG (0 = no jiggle). */
      public static double FLOWER_JIGGLE_DEG = 3;
      /** Jiggle frequency in Hz (back and forth cycles per second). */
      public static double FLOWER_JIGGLE_HZ = 3;

      /** Flower servo target: up position, or the down position with a square-wave jiggle. */
      private double flowerTarget(boolean down) {
          if (!down) return FLOWER_UP_DEG;
          if (FLOWER_JIGGLE_DEG == 0 || FLOWER_JIGGLE_HZ <= 0) return FLOWER_DOWN_DEG;
          double phase = (System.nanoTime() * 1e-9 * FLOWER_JIGGLE_HZ) % 1.0;
          return FLOWER_DOWN_DEG + (phase < 0.5 ? FLOWER_JIGGLE_DEG : -FLOWER_JIGGLE_DEG);
      }

      MotorEx IMotorF = new MotorEx();
      MotorEx IMotorB = new MotorEx();
      ServoDegrees SBServo = new ServoDegrees();
      ServoDegrees FServo = new ServoDegrees();


      private DigitalChannel frontSensor1;
      private DigitalChannel frontSensor2;
      private DigitalChannel frontSensor3;
      private DigitalChannel frontSensor4;
      private DigitalChannel middleSensor1;
      private DigitalChannel middleSensor2;
      // the up-facing IR centre sensor was triggered by sunlight; two lasers replace it (a single laser can pass through a ball's hole)
      private DigitalChannel centerLaser1;
      private DigitalChannel centerLaser2;






      public intakeHardware_doubleBot(OpModeEX opModeEX) {
          registerSubsystem(opModeEX, returnDefaultCommand());
      }


      public enum intakeState {
          off,
          intaking,

          ejecting,

          transfering

      }
      public enum FollowedIntakeState {
          off,
          intaking,

          ejecting,

          transfering

      }

      ElapsedTime ReverseTimer = new ElapsedTime();
      ElapsedTime IntakeTimer = new ElapsedTime();

      public intakeState State = intakeState.off;
      FollowedIntakeState followedState = FollowedIntakeState.off;

      public double Vertical = 0.00;
      public double IntakingDrection = 0;
      public boolean Flower = false;
      public double Count;

      double ITMFcurrentPower = 0;
      double ITMBcurrentPower = 0;
      public double shooterRPM;
      private int sensePhase = -1;
      ElapsedTime minblock = new ElapsedTime();
      // Keep the automatic over-capacity transfer short so one extra ball is moved,
      // then return to normal intake/blocker position instead of feeding repeatedly.
      private static final double OVERFLOW_TRANSFER_MS = 150.0;
      private final ElapsedTime overflowTransferTimer = new ElapsedTime();
      private boolean overflowTransferActive;
      private boolean overflowTransferLatched;

      @Override
      public void init() {

          LoopProfiler lp = LoopProfiler.active();
          sensePhase = lp == null ? -1 : lp.register("intake_sensorRead");   // splits the 8 sensor reads out of sched_intake
          IMotorF.initMotor("IMotorF", getOpMode().hardwareMap);
          IMotorB.initMotor("IMotorB", getOpMode().hardwareMap);
          SBServo.initServo("SBServo", getOpMode().hardwareMap);
          FServo.initServo("FServo", getOpMode().hardwareMap);

          frontSensor1 = getOpMode().hardwareMap.get(DigitalChannel.class, "frontSensor1");
          frontSensor2 = getOpMode().hardwareMap.get(DigitalChannel.class, "frontSensor2");
          frontSensor3 = getOpMode().hardwareMap.get(DigitalChannel.class, "frontSensor3");
          frontSensor4 = getOpMode().hardwareMap.get(DigitalChannel.class, "frontSensor4");
          middleSensor1 = getOpMode().hardwareMap.get(DigitalChannel.class, "middleSensor1");
          middleSensor2 = getOpMode().hardwareMap.get(DigitalChannel.class, "middleSensor2");
          centerLaser1 = getOpMode().hardwareMap.get(DigitalChannel.class, IntakeLaserConfig.LASER_1_NAME);
          centerLaser2 = getOpMode().hardwareMap.get(DigitalChannel.class, IntakeLaserConfig.LASER_2_NAME);
          IMotorB.setDirection(DcMotorSimple.Direction.FORWARD);
          IMotorF.setDirection(DcMotorSimple.Direction.REVERSE);

//
//
          frontSensor1.setMode(DigitalChannel.Mode.INPUT);
          frontSensor2.setMode(DigitalChannel.Mode.INPUT);
          frontSensor3.setMode(DigitalChannel.Mode.INPUT);
          frontSensor4.setMode(DigitalChannel.Mode.INPUT);
          middleSensor1.setMode(DigitalChannel.Mode.INPUT);
          middleSensor2.setMode(DigitalChannel.Mode.INPUT);
          centerLaser1.setMode(DigitalChannel.Mode.INPUT);
          centerLaser2.setMode(DigitalChannel.Mode.INPUT);






          SBServo.setRange(255);
          FServo.setRange(255);

      }

      /** The centre reading: true if EITHER laser sees a ball. The second laser is only read when the first does not trigger (saves a hub read). */
      private boolean centerTriggered() {
          // These laser inputs are active high on this robot: true means the beam is broken.
          return centerLaser1.getState() || centerLaser2.getState();
      }

      @Override
      public void execute() {
          //controls the motor relative to the state which will be set by a different loop
          if (Vertical> 0){
              IntakingDrection=1;
          } else if (Vertical < 0 ) {
              IntakingDrection= -1;
          }
          long tSense = LoopProfiler.t();
          double count = (frontSensor1.getState() ? 0 : 1) +(frontSensor2.getState() ? 0 : 1) + (frontSensor3.getState() ? 0 : 1) + (frontSensor4.getState() ? 0 : 1) + (middleSensor1.getState() ? 0 : 1) + (middleSensor2.getState() ? 0 : 1) + (centerTriggered() ? 1 : 0);

          if (sensePhase >= 0) LoopProfiler.add(sensePhase, tSense);
          if (count <= 4 && State == intakeState.intaking) {
              overflowTransferActive = false;
              overflowTransferLatched = false;
              if (!(followedState == FollowedIntakeState.intaking)){
                  followedState = FollowedIntakeState.intaking;
                  minblock.reset();
              }
          } else if (State == intakeState.intaking && shooterRPM > 100 && !overflowTransferLatched) {
              // Existing RPM gate retained: only begin the automatic extra-ball
              // transfer when the flywheel is already spinning.
              followedState = FollowedIntakeState.transfering;
              overflowTransferActive = true;
              overflowTransferLatched = true;
              overflowTransferTimer.reset();
          } else if (State == intakeState.off){
              followedState = FollowedIntakeState.off;
              overflowTransferActive = false;
              overflowTransferLatched = false;
          }
          if (State == intakeState.transfering){
              followedState = FollowedIntakeState.transfering;
              overflowTransferActive = false;
              overflowTransferLatched = false;
          }
          if (overflowTransferActive && overflowTransferTimer.milliseconds() >= OVERFLOW_TRANSFER_MS) {
              overflowTransferActive = false;
              followedState = FollowedIntakeState.off;
              // Stop the intake and return the blocker to its normal closed position.
              SBServo.setPosition(43.5);
          }
          FServo.setPosition(flowerTarget(Flower));
          Count = count;

          switch (followedState) {
              case off:

                  ITMFcurrentPower = 0;
                  ITMBcurrentPower = 0;

                  break;

              case intaking:
                  if (minblock.milliseconds() > 30 ) {
                      SBServo.setPosition(43.5);
                  }
                  if (IntakingDrection==1){
                      //front
                      ITMFcurrentPower = -1;
                      ITMBcurrentPower = 0;


                  } else if (IntakingDrection==-1) {
                      //back
                      ITMFcurrentPower = 0;
                      ITMBcurrentPower = -1;


                  }else {
                      //continue
                      if (IntakingDrection == 1) {
                          ITMFcurrentPower = -1;
                          ITMBcurrentPower = 0;

                      } else if (IntakingDrection == -1) {
                          ITMFcurrentPower = 0;
                          ITMBcurrentPower = -1;

                      } else if (IntakingDrection == 0) {
                          ITMFcurrentPower = -1;
                          ITMBcurrentPower = -1;
                      }


                  }

                  break;

              case ejecting:
                  SBServo.setPosition(43.5);

                  if (IntakingDrection==1){
                      //front
                      ITMFcurrentPower = 1;
                      ITMBcurrentPower = 0;

                  } else if (IntakingDrection==-1) {
                      //back
                      ITMFcurrentPower = 0;
                      ITMBcurrentPower = 1;

                  }else {
                      ITMFcurrentPower = 1;
                      ITMBcurrentPower = 1;
                  }

                  break;


              case transfering:
                  //open
                  //continue
                  //transfer
                  SBServo.setPosition(20);

                      //front
                      ITMFcurrentPower = -1;
                      ITMBcurrentPower = -1;

          }


          IMotorF.update(ITMFcurrentPower);
          IMotorB.update(ITMBcurrentPower);



      }


  }
