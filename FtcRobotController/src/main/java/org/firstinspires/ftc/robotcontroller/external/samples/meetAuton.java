package org.firstinspires.ftc.robotcontroller.external.samples;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

@Autonomous
@Disabled
public class meetAuton extends LinearOpMode {
    private DcMotor shooter, shooter2, transition, loader, leftFront, rightFront, leftBack, rightBack;

    public void init(HardwareMap hwMap) {
        shooter = hwMap.get(DcMotor.class, "shooter");
        shooter.setMode(DcMotor. RunMode.RUN_USING_ENCODER);
        shooter2 = hwMap.get(DcMotor.class,"shooter2");
        shooter2.setMode(DcMotor. RunMode.RUN_USING_ENCODER);
        shooter2.setDirection(DcMotorSimple.Direction.REVERSE);
        loader = hwMap.get(DcMotor.class, "loader");
        loader.setDirection(DcMotorSimple.Direction.REVERSE);
        transition = hwMap.get(DcMotor.class, "transition");
        transition.setDirection(DcMotorSimple.Direction.REVERSE);
        rightFront = hwMap.get(DcMotor.class,"rightFront" );
        rightFront.setDirection(DcMotorSimple.Direction.REVERSE);
        rightBack = hwMap.get(DcMotor.class,"rightBack" );
        rightBack.setDirection(DcMotorSimple.Direction.REVERSE);
        leftBack = hwMap.get(DcMotor.class,"leftBack" );
        leftFront = hwMap.get(DcMotor.class,"leftFront" );
    }

    @Override
    public void runOpMode() {
        init(hardwareMap);
        waitForStart();
        shooter.setPower(1.0);
        shooter2.setPower(1.0);
        telemetry.addData("motorSpeed", shooter);
        sleep(2000);
        transition.setPower(0.5);
        loader.setPower(0.5);
        sleep(5000);
        shooter.setPower(0.0);
        shooter2.setPower(0.0);
        transition.setPower(0.0);
        loader.setPower(0.0);
        leftBack.setPower(0.5);
        rightBack.setPower(0.5);
        leftFront.setPower(0.5);
        rightFront.setPower(0.5);
        sleep(1000);
        leftBack.setPower(0.0);
        rightBack.setPower(0.0);
        leftFront.setPower(0.0);
        rightFront.setPower(0.0);
    }
}
