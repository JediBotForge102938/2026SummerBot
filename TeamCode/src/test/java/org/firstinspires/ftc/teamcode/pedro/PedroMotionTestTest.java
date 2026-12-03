package org.firstinspires.ftc.teamcode.pedro;

import static org.junit.Assert.*;
import static org.mockito.Mockito.*;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import org.junit.Test;
import org.mockito.ArgumentCaptor;
import org.mockito.InOrder;

public class PedroMotionTestTest {
    @Test
    public void holdResetsThenHoldsAndDoesNotFollowPaths() {
        Follower follower = mock(Follower.class);
        PedroMotionTest test = new PedroMotionTest(follower, PedroMotionTest.Mode.HOLD, 0);
        test.start();
        test.update();
        InOrder calls = inOrder(follower);
        calls.verify(follower).setPose(any(Pose.class));
        calls.verify(follower).update();
        calls.verify(follower).hold(any(Pose.class));
        calls.verify(follower).update();
        verify(follower, never()).follow(any(Path.class));
        verify(follower, never()).atParametricEnd();
    }

    @Test
    public void lineAndCurveAlternateTheSamePathsAsAutoTune() {
        for (PedroMotionTest.Mode mode : new PedroMotionTest.Mode[] {
                PedroMotionTest.Mode.LINE, PedroMotionTest.Mode.CURVE}) {
            Follower follower = mock(Follower.class);
            when(follower.atParametricEnd()).thenReturn(false, true, true);
            PedroMotionTest test = new PedroMotionTest(follower, mode, 24);
            test.start();
            test.update();
            test.update();
            test.update();

            ArgumentCaptor<Path> paths = ArgumentCaptor.forClass(Path.class);
            verify(follower, times(3)).follow(paths.capture());
            Path outbound = paths.getAllValues().get(0);
            Path inbound = paths.getAllValues().get(1);
            assertSame(outbound, paths.getAllValues().get(2));
            assertPose(outbound.get(0), 0, 0);
            assertPose(outbound.get(1), 24, mode == PedroMotionTest.Mode.LINE ? 0 : 24);
            assertPose(inbound.get(0), 24, mode == PedroMotionTest.Mode.LINE ? 0 : 24);
            assertPose(inbound.get(1), 0, 0);
            if (mode == PedroMotionTest.Mode.LINE) {
                assertEquals(0, outbound.heading(0.5), 1e-9);
                assertEquals(0, inbound.heading(0.5), 1e-9);
            } else {
                assertEquals(6, outbound.get(0.5).y(), 1e-9);
                assertEquals(0, outbound.heading(0), 1e-9);
                assertEquals(Math.PI / 2, outbound.heading(1), 1e-9);
                assertEquals(-Math.PI / 2, Math.atan2(Math.sin(inbound.heading(0)),
                        Math.cos(inbound.heading(0))), 1e-9);
            }
        }
    }

    @Test
    public void pathsRejectInvalidDistances() {
        Follower follower = mock(Follower.class);
        for (double distance : new double[] {0, -1, Double.NaN, Double.POSITIVE_INFINITY}) {
            assertThrows(IllegalArgumentException.class,
                    () -> new PedroMotionTest(follower, PedroMotionTest.Mode.LINE, distance));
        }
    }

    private static void assertPose(Pose pose, double x, double y) {
        assertEquals(x, pose.x(), 1e-9);
        assertEquals(y, pose.y(), 1e-9);
    }
}
