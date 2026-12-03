package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.teamcode.pedro.PedroMotionTest;

@TeleOp(name = "Pedro Curve Test", group = "2 - (Tests)")
public final class PedroCurveTest extends PedroMotionTestOpMode {
    public PedroCurveTest() {
        super(PedroMotionTest.Mode.CURVE);
    }
}
