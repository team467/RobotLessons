// package first.robot.subsystems.claw;

// import org.wpilib.command3.Command;
// import org.wpilib.command3.Mechanism;
// import org.wpilib.epilogue.Logged;

// import com.revrobotics.spark.SparkLowLevel.MotorType;

// import com.revrobotics.spark.SparkMax;

// import first.robot.Schematic;
// import first.robot.mechanical.Mechanical;

// /** The elevator moves the body up and down (the y-axis). */
// @Logged
// public class Claw implements Mechanism {

//   private final SparkMax motor;

//   public Claw() {
    
//     this.motor = Mechanical.createSparkMax(Schematic.ELEVATOR_SPARK_MAX_CAN_ID, MotorType.kBrushless);
//     setDefaultCommand(hold()); 
//   }


//   public Command open() {
//     return run(coroutine -> {
//       while (true) {
//         motor.setVoltage(4.0); // Add code here to move the extender out.
//         coroutine.yield();
//       }
//     }).named("Claw Open");
//   }

//   public Command close() {
//     return run(coroutine -> {
//       while (true) {
//         motor.setVoltage(-4.0); // Add code here to move the extender in.
//         coroutine.yield();
//       }
//     }).named("Claw Close");
//   }

//   public Command hold() {
//     return run(coroutine -> {
//       while (true) {
//         motor.setVoltage(0.0); // Add code here to stop the extender from moving.
//         coroutine.yield();
//       }
//     }).named("Claw Hold");
//   }
// }

