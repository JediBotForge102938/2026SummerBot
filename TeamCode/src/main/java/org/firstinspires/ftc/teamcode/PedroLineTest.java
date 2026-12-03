package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.teamcode.pedro.PedroMotionTest;

@TeleOp(name = "Pedro Line Test", group = "2 - (Tests)")
public final class PedroLineTest extends PedroMotionTestOpMode {
    public PedroLineTest() {
        super(PedroMotionTest.Mode.LINE);
    }
}
