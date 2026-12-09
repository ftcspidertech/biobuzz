package org.firstinspires.ftc.teamcode.biobuzz.controllers;

 import com.qualcomm.robotcore.hardware.DcMotorSimple;
 import com.qualcomm.robotcore.hardware.DistanceSensor;
 import com.qualcomm.robotcore.hardware.HardwareMap;
 import com.qualcomm.robotcore.hardware.DcMotorEx;
 import com.qualcomm.robotcore.hardware.Gamepad;
 import org.firstinspires.ftc.robotcore.external.Telemetry;
 import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

 import com.qualcomm.robotcore.util.ElapsedTime;

 public class IntakeController {

     private DcMotorEx intakeMotor;
     private Gamepad gamepad;
//     public double regularPower = 1.0;//POSSIBLE CHNAGES
//     public double shootPower = 1.0;
     private Telemetry telemetry;
     private boolean isRunning = false;
     private boolean isIntakeMode = true;
     private ElapsedTime stallTimer =  new ElapsedTime();
     private final double MIN_WAIT = 0.5; // seconds
     //public double minVel = 0.6;
     //private double velocity,maxVelocity=0,minVelocity=10000;
     public final long RELEASE_TIME = 0; // ms
     private final long RETRY_TIME = 50; // ms
     private boolean isVariableSpeed = false;
     private double speed;
     private static final double DEFAULT_SPEED = 700;
     private final double MAX_VELOCITY = 1400;
     private final double MIN_VELOCITY = 250; // 250 ticks
     private final double MIN_SPINDEXER_VELOCITY = 25; // 25 ticks
     private double preVelocity = 0;
     private SpinDexerController spinDexerController = null;

     private int stallCount = 0;
     private boolean isFull = false;
     private ElapsedTime pushTimer, pushIntervalTimer;
     private static final double MAX_WINDOW_SECONDS = 4;
     private static final double MAX_INTERVAL_SECONDS = 0.75;
     private static final int STALL_THRESHOLD = 3;
     private int numResets = 0;
     private static final int RESET_THRESHOLD = 2;

//     private NormalizedColorSensor colorSensor;
     private DistanceSensor distanceSensor;
     public boolean collectionMode;
     private double ballDistance=4, preBallDistance=4; // cm
//     private boolean ballDetected = false;
//     private int numBalls = 0;
     private final double BALL_TRAPPED_DISTANCE = 1.7; // cm
     private boolean isTrappedCondition;
     //private ControlMode controlMode = ControlMode.Init;
     public boolean mixedMode = false;
     public boolean stoppedForStall = false;

     public IntakeController(HardwareMap hardwareMap, Gamepad pad, Telemetry tmetry){
         intakeMotor = hardwareMap.get(DcMotorEx.class, "intake");
         intakeMotor.setDirection(DcMotorSimple.Direction.REVERSE);

         //distanceSensor = hardwareMap.get(DistanceSensor.class, "entrySensor");

         gamepad = pad;
         telemetry = tmetry;
         collectionMode = false;
         pushTimer = new ElapsedTime();
         pushIntervalTimer = new ElapsedTime();

         speed = DEFAULT_SPEED;
     }

     public IntakeController(HardwareMap hardwareMap, Gamepad pad, Telemetry tmetry,
                             SpinDexerController sController){
         this(hardwareMap,pad,tmetry);
         spinDexerController = sController;
     }

     public void run(){
         updateSpeed();
         if (gamepad.startWasPressed()) {
             collectionMode = true;
             mixedMode = false;
             stoppedForStall = false;
             isFull = false;
             numResets = 0;
             stallCount = 0;
             if(!isRunning){
                setSpeed(speed); // forward direction
             }else{
                 if(isIntakeMode){ // forward direction
                     stop();
                     collectionMode = false;
                 }else{ // reverse direction
                     stop();
                     setSpeed(speed); // Set forward direction
                 }
             }
             isIntakeMode = true;
         }else if(gamepad.backWasPressed()){
             collectionMode = true;
             mixedMode = false;
             stoppedForStall = false;
             isFull = false;
             numResets = 0;
             stallCount = 0;
             if(!isRunning){
                 setSpeed(-speed); // reverse direction
             }else{
                 if(isIntakeMode){ // forward direction
                     stop();
                     setSpeed(-speed); // reverse direction
                 }else{
                     stop();
                     collectionMode = false;
                 }
             }
             isIntakeMode = false;
         }
         else {
             if(collectionMode){
                 if(!isRunning){
                     if(isIntakeMode) {
                         setSpeed(speed);
                     }else{
                         setSpeed(-speed);
                     }
                 }
                 spinDexerController.setDefaultPower();
             }else{
                 if(isRunning) {
                     if(mixedMode){
                         setSpeed(speed);
                         spinDexerController.setDefaultPower();
                     }else{
                         stop();
                         return;
                     }
                 }else{
                     if(mixedMode){
                         setSpeed(speed);
                         spinDexerController.setDefaultPower();
                     }else{
                         return;
                     }
                 }
             }
         }

         // Check trapped cases, when intake/spin indexer motor may stall.
         //ballDistance = distanceSensor.getDistance(DistanceUnit.CM);
//         if(ballDistance>=3.5){
//             ballDetected = false;
//         }
         checkTrapCases();

//         countBallsInSpinDexer();
//         preBallDistance = ballDistance;

         telemetry.addData("velocity=","%.0f ticks/sec", ((DcMotorEx)intakeMotor).getVelocity());
//         telemetry.addData("Ball Distance = ", ballDistance);
//         telemetry.addData("Stalls: ", "stall count=%d Num of resets=%d", stallCount, numResets);
//         telemetry.addData("isFull: ", isFull);

         if(isFull){// || numResets>=RESET_THRESHOLD
//             spinDexerController.stop(); // Use magnetic limit switch to stop at a pole.
             releaseBall(RETRY_TIME,speed);
             stop();
             collectionMode = false;
             mixedMode = false;
             isFull = false;
             stallCount = 0;
             numResets = 0;
             stoppedForStall = true;
         }

     }

     private boolean releaseTrappedBallInSpinDexer(){
         if(ballDistance>BALL_TRAPPED_DISTANCE){
             return false;
         }

         reverseAndForward();
         countStalls();

         return true;
     }

     private void reverseAndForward(){
         double spd = speed; // MAX_VELOCITY
         setSpeed(-spd);
         spinDexerController.reverseDirection();
         waitms((int)(0.5*RELEASE_TIME));
         spinDexerController.reverseDirection();
         waitms((int)(0.5*RELEASE_TIME));
         start();
     }

//     private void countBallsInSpinDexer(){
//         if(isTrappedCondition) {
//             removeBall();
//         }else{
//             addBall();
//         }
//     }

//     private void removeBall(){
//         if(ballDetected && preVelocity<0){
//             numBalls--;
//             if(numBalls<0){
//                 numBalls = 0;
//             }
//             ballDetected = false;
//         }
//     }
//     private void addBall(){
//         if(ballDistance<=2.15){ // cm
//             if(!ballDetected && preVelocity>0){
//                 ballDetected = true;
//                 numBalls++;
//             }
//         }
//     }
     public void checkTrapCases(){
         isTrappedCondition = false;

//         if(releaseTrappedBallInSpinDexer()){
//             isTrappedCondition = true;
//             return;
//         }

         if (stallTimer.seconds()<MIN_WAIT){
             return;
         }
        double spinDexerVelocity = Math.abs(spinDexerController.getVelocity());
        double intakeVelocity = Math.abs(((DcMotorEx)intakeMotor).getVelocity());

        if (spinDexerVelocity<MIN_SPINDEXER_VELOCITY && intakeVelocity<MIN_VELOCITY){
            // Both motors stalled - ball stuck in spin indexer.
            //releaseBall(RELEASE_TIME, MAX_VELOCITY);
            reverseAndForward();
            isTrappedCondition = true;
            countStalls();
        }else if(spinDexerVelocity<MIN_SPINDEXER_VELOCITY && intakeVelocity>MIN_VELOCITY){
            // Spin indexer stalled when a ball either hits the spin indexer's wall or pushes an
            // existing ball in a slot.
            releaseBall(RETRY_TIME, speed);
            isTrappedCondition = true;
            countStalls();
        }else if(spinDexerVelocity>MIN_SPINDEXER_VELOCITY && intakeVelocity<MIN_VELOCITY) {
            // Intake motor stalled since a ball is trapped in the ramp.
            releaseBall(RELEASE_TIME, MAX_VELOCITY);
        }// else if(spinDexerVelocity>MIN_SPINDEXER_VELOCITY && intakeVelocity>MIN_VELOCITY){}
     }

/*
     public void countStalls(){
         isFull = false;
         if(pushTimer.seconds()>4 || pushIntervalTimer.seconds()>1.25){
             stallCount = 0;
         }
         if(stallCount==0){
             pushTimer.reset();
         }
         stallCount++;
         pushIntervalTimer.reset();
         if(stallCount>=4) {
             isFull = true;
             stallCount = 0;
         }
     }
*/

     public double getPower(){
         return intakeMotor.getPower();
     }
     public void countStalls() {
         boolean isWindowExpired = pushTimer.seconds() > MAX_WINDOW_SECONDS;
         boolean isIntervalExpired = pushIntervalTimer.seconds() > MAX_INTERVAL_SECONDS;

         if (stallCount == 0 || isWindowExpired || isIntervalExpired) {
             stallCount = 1;
             pushTimer.reset();
             numResets++;
         } else {
             stallCount++;
         }

         pushIntervalTimer.reset();
         isFull = (stallCount >= STALL_THRESHOLD);

         if (isFull) {
             stallCount = 0;
         }
     }


//     public boolean stopAndRunIfSpinDexerStalled(long reverseTime, long stopTime){
//         boolean flag = false;
//         if(spinDexerController==null){
//             return flag;
//         }
//         if(stallTimer.seconds()>MIN_WAIT &&
//                 Math.abs(spinDexerController.getVelocity())<50 &&
//                 Math.abs(((DcMotorEx)intakeMotor).getVelocity())<MIN_VELOCITY){
//             //if(isSpinDexerFull()){
//             //    stopIfStalled(250);
//             //}else{
//                 stopIfStalled(reverseTime);
//                 waitms(stopTime);
//                 start();
//             //}
//             flag = true;
//         }
//         return flag;
//     }
     public void setIsVariableSpeed(boolean value){
         isVariableSpeed = value;
     }

     public void updateSpeed(){
         if(!isVariableSpeed){
             return;
         }
         double step = 50; // ticks
         if (gamepad.aWasPressed()) {
             speed += step;
             speed = Math.min(speed, MAX_VELOCITY);
         }else if(gamepad.bWasPressed()){
             speed -= step;
             speed = Math.max(speed, MIN_VELOCITY);
         }
//         telemetry.addData("speed=",speed);
     }

     public void setSpeed(double velocity){
         if(velocity== preVelocity){
             return;
         }

         ((DcMotorEx)intakeMotor).setVelocity(velocity);
//         telemetry.addData("velocity=",velocity);
         //telemetry.update();

         preVelocity = velocity;

         if(!isRunning) {
             isRunning = true;
         }
         stallTimer.reset();
     }

     private void setPower(double power){
         if(power==intakeMotor.getPower()){
             return;
         }

         intakeMotor.setPower(power);

         isRunning = true;
         stallTimer.reset();
     }

     public void start(){
         if(isIntakeMode){
//             setPower(regularPower);
             setSpeed(speed);
         }else{
//             setPower(-regularPower);
             setSpeed(-speed);

         }
     }

     public void stop(){
         intakeMotor.setPower(0.0);
         isRunning = false;
     }

//     public void releaseBallIfStop(){
//         if(intakeMotor.getPower()==0){
//             releaseBall(RELEASE_TIME);
//         }
//     }

//     public void stopIfStalled(long waitTime){
//         if(stallTimer.seconds()>MIN_WAIT && intakeMotor.getPower()!=0 &&
//            Math.abs(intakeMotor.getVelocity())<MIN_VELOCITY){
//             // First, set opposite motion to release the pressure on the exit door.
//             if(isIntakeMode){
//                 //setPower(-regularPower);
//                 stop();
//                 setSpeed(-MAX_VELOCITY);
//                 try{
//                     Thread.sleep(waitTime);
//                 }catch(InterruptedException e){
//                     telemetry.addData("Error: ", e.getMessage());
//                 }
//             }
//             // Next, stop the motion.
//             stop();
//         }
//     }

//     public void releaseBallIfStalled(){
//         if(stallTimer.seconds()>MIN_WAIT && intakeMotor.getPower()!=0 &&
//            Math.abs(intakeMotor.getVelocity())<MIN_VELOCITY){
//
//                stop();
//                releaseBall(RELEASE_TIME);
//
//         }
//     }

//     private void releaseBall(long waitTime){
//         // Run the motor to reverse direction
//         setSpeed(-MAX_VELOCITY);
//         // Wait enough to release one ball
//         waitms(waitTime);
//
//         // Reset the motor to its regular motion direction.
//         setSpeed(speed);
//     }

     private void releaseBall(long waitTime, double reverseSpeed){
         // Run the motor to reverse direction
         setSpeed(-Math.abs(reverseSpeed));

         // Wait enough to release one ball
         waitms(waitTime);

         // Set regular forward speed.
         setSpeed(speed);
     }

//     public void restartIfStalled(boolean youCanRestart){
//         if(youCanRestart && intakeMotor.getPower()==0){
//             start();
//         }
//     }

//     public void setShootPower(){
//         setPower(shootPower);
//     }

//     public void setShootPower(boolean youCanChange){
//         if(youCanChange){
//             setPower(shootPower);
//         }
//     }

//     public void resetSpeed(){
//         resetPower();
//     }

//     public void resetPower(){
//         start();
//     }

     private void waitms(long waitTime){
         try{
             Thread.sleep(waitTime);
         }catch(InterruptedException e){
             telemetry.addData("Error: ", e.getMessage());
         }
     }
 }
