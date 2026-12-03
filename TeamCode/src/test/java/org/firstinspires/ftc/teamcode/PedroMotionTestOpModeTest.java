package org.firstinspires.ftc.teamcode;

import static org.mockito.Mockito.*;

import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.localizers.OTOSLocalizer;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.pedro.PedroConstants;
import org.firstinspires.ftc.teamcode.subsystems.RobotProfile;
import org.junit.Test;
import org.mockito.MockedStatic;

public class PedroMotionTestOpModeTest {
    @Test
    public void lineAndCurveAdjustDistanceOncePerPressAndClamp() {
        RobotProfile profile = TestProfiles.starter();
        ForesightConfig config = PedroConstants.foresightConfig(profile);
        for (PedroMotionTestOpMode op : new PedroMotionTestOpMode[] {
                new PedroLineTest(), new PedroCurveTest()}) {
            Mecanum drivetrain = mock(Mecanum.class);
            OTOSLocalizer localizer = mock(OTOSLocalizer.class);
            try (MockedStatic<RobotProfile> profiles = mockStatic(RobotProfile.class);
                 MockedStatic<PedroConstants> constants = mockStatic(PedroConstants.class)) {
                profiles.when(() -> RobotProfile.loadActive(null)).thenReturn(profile);
                op.hardwareMap = mock(HardwareMap.class);
                op.gamepad1 = mock(Gamepad.class);
                op.telemetry = mock(Telemetry.class);
                constants.when(() -> PedroConstants.drivetrain(op.hardwareMap)).thenReturn(drivetrain);
                constants.when(() -> PedroConstants.localizer(op.hardwareMap)).thenReturn(localizer);
                constants.when(() -> PedroConstants.foresightConfig(profile))
                        .thenReturn(config);
                op.init();
                verify(op.telemetry).addData("Distance (in)", "%.0f", 48.0);
                constants.verify(() -> PedroConstants.foresightConfig(profile));

                op.gamepad1.dpad_right = true;
                op.init_loop();
                op.init_loop();
                verify(op.telemetry, times(2)).addData("Distance (in)", "%.0f", 54.0);
                for (int i = 0; i < 30; i++) {
                    op.gamepad1.dpad_right = false;
                    op.init_loop();
                    op.gamepad1.dpad_right = true;
                    op.init_loop();
                }
                clearInvocations(op.telemetry);
                op.init_loop();
                verify(op.telemetry).addData("Distance (in)", "%.0f", 144.0);
                for (int i = 0; i < 30; i++) {
                    op.gamepad1.dpad_right = false;
                    op.gamepad1.dpad_left = false;
                    op.init_loop();
                    op.gamepad1.dpad_left = true;
                    op.init_loop();
                }
                clearInvocations(op.telemetry);
                op.init_loop();
                verify(op.telemetry).addData("Distance (in)", "%.0f", 6.0);
                op.stop();
                verify(drivetrain).stop();
            }
        }
    }
}
