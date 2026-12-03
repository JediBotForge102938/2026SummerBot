package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.teamcode.pedro.PedroMotionTest;

@TeleOp(name = "Pedro Hold Test", group = "2 - (Tests)")
public final class PedroHoldTest extends PedroMotionTestOpMode {
    public PedroHoldTest() {
        super(PedroMotionTest.Mode.HOLD);
    }
}
